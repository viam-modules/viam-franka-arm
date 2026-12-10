package arm

/*
#include <stdlib.h>
#include "cbinding.h"
*/
import "C"

import (
	"context"
	"errors"
	"fmt"
	"math"
	"os"
	"sync"
	"sync/atomic"
	"unsafe"

	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
)

const (
	// ModelNameGripper is the Franka Hand model name.
	ModelNameGripper = "gripper"

	// Default Franka Hand kinematics: ~80 mm max travel, sensible default speeds.
	defaultGripperSpeed = 0.05  // m/s
	defaultGripperForce = 20.0  // N
	defaultEpsilonInner = 0.005 // m
	defaultEpsilonOuter = 0.005 // m
	openTargetMeters    = 0.08  // commanded open width
	graspTargetMeters   = 0.0   // close as far as possible (object decides)
	holdingThresholdM   = 0.001 // jaws within 1 mm of fully closed = nothing held

	defaultHandSTLFile = "meshes/panda/hand.stl"
)

// GripperModel is the resource model for the Franka Hand.
var GripperModel = family.WithModel(ModelNameGripper)

func init() {
	resource.RegisterComponent(
		gripper.API,
		GripperModel,
		resource.Registration[gripper.Gripper, *GripperConfig]{
			Constructor: newFrankaGripper,
		},
	)
}

// GripperConfig holds the resource attributes for the Franka Hand.
type GripperConfig struct {
	Host  string  `json:"host"`
	Speed float64 `json:"speed,omitempty"`
	Force float64 `json:"force,omitempty"`
	// SkipHoming skips the calibration sweep at startup. Default false.
	SkipHoming bool `json:"skip_homing,omitempty"`
	// EndEffector names the gripper/end-effector mounted on the hand. The named
	// STL is used as the gripper's collision geometry instead of the default
	// hand mesh. Leave empty for the standard Franka Hand. See endEffectorSTLs
	// for valid names.
	EndEffector string `json:"end_effector,omitempty"`
}

// Validate the GripperConfig.
func (c *GripperConfig) Validate(path string) ([]string, []string, error) {
	if c.Host == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "host")
	}
	if c.Speed < 0 || c.Speed > 0.2 {
		return nil, nil, fmt.Errorf("speed must be in [0, 0.2] m/s")
	}
	if c.Force < 0 || c.Force > 80 {
		return nil, nil, fmt.Errorf("force must be in [0, 80] N")
	}
	if c.EndEffector != "" {
		if _, ok := endEffectorSTLs[c.EndEffector]; !ok {
			names := make([]string, 0, len(endEffectorSTLs))
			for k := range endEffectorSTLs {
				names = append(names, k)
			}
			return nil, nil, fmt.Errorf("end_effector %q is not one of %v", c.EndEffector, names)
		}
	}
	return nil, nil, nil
}

func (c *GripperConfig) speed() float64 {
	if c.Speed == 0 {
		return defaultGripperSpeed
	}
	return c.Speed
}

func (c *GripperConfig) force() float64 {
	if c.Force == 0 {
		return defaultGripperForce
	}
	return c.Force
}

type frankaGripper struct {
	resource.Named
	resource.AlwaysRebuild

	conf      *GripperConfig
	logger    logging.Logger
	mf        referenceframe.Model
	geometry  spatialmath.Geometry
	maxWidthM atomic.Value // float64

	mu     sync.Mutex
	handle *C.fr_gripper_t
	closed atomic.Bool
	motion gripperMotion
}

// handSTLPath resolves the Franka Hand collision mesh next to the module
// binary using VIAM_MODULE_ROOT, falling back to a local relative path.
func handSTLPath() string {
	if root := os.Getenv("VIAM_MODULE_ROOT"); root != "" {
		return fmt.Sprintf("%s/arm/%s", root, defaultHandSTLFile)
	}
	return "arm/" + defaultHandSTLFile
}

func newFrankaGripper(
	ctx context.Context,
	_ resource.Dependencies,
	config resource.Config,
	logger logging.Logger,
) (gripper.Gripper, error) {
	cfg, err := resource.NativeConfig[*GripperConfig](config)
	if err != nil {
		return nil, err
	}

	g := &frankaGripper{
		Named:  config.ResourceName().AsNamed(),
		conf:   cfg,
		logger: logger,
		mf:     referenceframe.NewSimpleModel("franka-hand"),
	}
	meshPath := handSTLPath()
	if cfg.EndEffector != "" {
		meshPath = endEffectorSTLPath(endEffectorSTLs[cfg.EndEffector])
	}
	if mesh, err := spatialmath.NewMeshFromSTLFile(meshPath); err == nil {
		g.geometry = mesh
	} else {
		logger.Warnf("franka-hand: %s not loaded, gripper will not render in 3D Scene: %v", meshPath, err)
	}
	g.maxWidthM.Store(openTargetMeters)

	if err := g.connect(); err != nil {
		return nil, err
	}

	if !cfg.SkipHoming {
		if rc, msg := withErrBuf(func(buf *C.char, n C.size_t) C.int {
			return C.fr_gripper_homing(g.handle, buf, n)
		}); rc != C.FR_OK {
			_ = g.Close(ctx)
			return nil, fmt.Errorf("gripper homing: %s", msg)
		}
	}

	// Read once to capture the device's max_width.
	if w, max, err := g.readState(); err == nil {
		g.maxWidthM.Store(max)
		g.logger.Debugf("franka-hand: width=%.3fm max=%.3fm", w, max)
	}

	return g, nil
}

func (g *frankaGripper) connect() error {
	chost := C.CString(g.conf.Host)
	defer C.free(unsafe.Pointer(chost))

	var h *C.fr_gripper_t
	rc, msg := withErrBuf(func(buf *C.char, n C.size_t) C.int {
		return C.fr_gripper_connect(chost, &h, buf, n)
	})
	if rc != C.FR_OK {
		return fmt.Errorf("fr_gripper_connect %s: %s", g.conf.Host, msg)
	}
	g.handle = h
	return nil
}

func (g *frankaGripper) readState() (width, max float64, err error) {
	var w, m C.double
	rc, msg := withErrBuf(func(buf *C.char, n C.size_t) C.int {
		return C.fr_gripper_read_state(g.handle, &w, &m, buf, n)
	})
	if rc != C.FR_OK {
		return 0, 0, fmt.Errorf("gripper read_state: %s", msg)
	}
	return float64(w), float64(m), nil
}

// Open releases the jaws to their fully open position.
func (g *frankaGripper) Open(ctx context.Context, extra map[string]any) error {
	return g.move(ctx, g.maxWidthM.Load().(float64), "open")
}

// SetPercentOpen moves the jaws to percentOpen of max_width (0 = closed, 1 = open).
func (g *frankaGripper) SetPercentOpen(ctx context.Context, percentOpen float64, extra map[string]any) error {
	if !(percentOpen >= 0 && percentOpen <= 1) {
		return fmt.Errorf("percent open must be in [0, 1], got %v", percentOpen)
	}
	return g.move(ctx, percentOpen*g.maxWidthM.Load().(float64), "set percent open")
}

// PercentOpen reports the current jaw width as a fraction of max_width.
func (g *frankaGripper) PercentOpen(ctx context.Context, extra map[string]any) (float64, error) {
	w, max, err := g.readState()
	if err != nil {
		return 0, err
	}
	if max <= 0 {
		return 0, fmt.Errorf("gripper reported max_width %v", max)
	}
	return math.Max(0, math.Min(1, w/max)), nil
}

// Properties reports that this gripper supports SetPercentOpen and PercentOpen.
func (g *frankaGripper) Properties(ctx context.Context, extra map[string]any) (gripper.Properties, error) {
	return gripper.Properties{PercentOpenSupported: true}, nil
}

// move drives the jaws to target metres at the configured speed.
func (g *frankaGripper) move(ctx context.Context, target float64, op string) error {
	if g.closed.Load() {
		return errors.New("gripper closed")
	}
	return g.motion.do(ctx, func() error {
		rc, msg := withErrBuf(func(buf *C.char, n C.size_t) C.int {
			return C.fr_gripper_move(g.handle, C.double(target), C.double(g.conf.speed()), buf, n)
		})
		if rc != C.FR_OK {
			return fmt.Errorf("gripper %s: %s", op, msg)
		}
		return nil
	}, g.stopMotion)
}

// Grab attempts to grasp an unknown-width object. Returns true if the grasp
// reports holding something.
func (g *frankaGripper) Grab(ctx context.Context, extra map[string]any) (bool, error) {
	if g.closed.Load() {
		return false, errors.New("gripper closed")
	}
	err := g.motion.do(ctx, func() error {
		rc, msg := withErrBuf(func(buf *C.char, n C.size_t) C.int {
			return C.fr_gripper_grasp(
				g.handle,
				C.double(graspTargetMeters),
				C.double(g.conf.speed()),
				C.double(g.conf.force()),
				C.double(defaultEpsilonInner),
				C.double(defaultEpsilonOuter),
				buf, n,
			)
		})
		if rc != C.FR_OK {
			return errors.New(msg)
		}
		return nil
	}, g.stopMotion)
	if errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) {
		return false, err
	}
	// libfranka returns false (translated to ErrCommand) when the jaws closed
	// past the target without grasping. That's a normal "nothing there" outcome
	// for the Grab semantics: report holding=false rather than an error.
	return g.isHolding()
}

func (g *frankaGripper) isHolding() (bool, error) {
	w, _, err := g.readState()
	if err != nil {
		return false, err
	}
	return w > holdingThresholdM, nil
}

// Stop interrupts an in-flight gripper motion.
func (g *frankaGripper) Stop(ctx context.Context, extra map[string]any) error {
	g.motion.cancel()
	return g.stopMotion()
}

func (g *frankaGripper) stopMotion() error {
	rc, msg := withErrBuf(func(buf *C.char, n C.size_t) C.int {
		return C.fr_gripper_stop(g.handle, buf, n)
	})
	if rc != C.FR_OK {
		return fmt.Errorf("gripper stop: %s", msg)
	}
	return nil
}

// IsMoving reports whether the gripper is mid-motion.
func (g *frankaGripper) IsMoving(ctx context.Context) (bool, error) {
	return g.motion.moving.Load(), nil
}

// IsHoldingSomething reads the current jaw width and infers a holding state.
func (g *frankaGripper) IsHoldingSomething(
	ctx context.Context,
	extra map[string]any,
) (gripper.HoldingStatus, error) {
	w, max, err := g.readState()
	if err != nil {
		return gripper.HoldingStatus{}, err
	}
	holding := w > holdingThresholdM && w < max-holdingThresholdM
	return gripper.HoldingStatus{
		IsHoldingSomething: holding,
		Meta: map[string]any{
			"width_m":     w,
			"max_width_m": max,
		},
	}, nil
}

// Geometries returns the Franka Hand collision mesh (hand.stl) so the gripper
// renders in the 3D Scene tab.
func (g *frankaGripper) Geometries(ctx context.Context, extra map[string]any) ([]spatialmath.Geometry, error) {
	if g.geometry == nil {
		return []spatialmath.Geometry{}, nil
	}
	return []spatialmath.Geometry{g.geometry}, nil
}

// Kinematics returns the gripper's frame model (a simple TCP placeholder).
func (g *frankaGripper) Kinematics(ctx context.Context) (referenceframe.Model, error) {
	return g.mf, nil
}

// CurrentInputs reports the current jaw width in meters as a single Input.
func (g *frankaGripper) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	w, _, err := g.readState()
	if err != nil {
		return nil, err
	}
	return []referenceframe.Input{w}, nil
}

// GoToInputs is a no-op stub: motion planning never drives the gripper through
// the frame system. The Viam gripper API uses Open/Grab instead.
func (g *frankaGripper) GoToInputs(ctx context.Context, inputs ...[]referenceframe.Input) error {
	return nil
}

// Close releases the C handle.
func (g *frankaGripper) Close(ctx context.Context) error {
	if !g.closed.CompareAndSwap(false, true) {
		return nil
	}
	g.mu.Lock()
	defer g.mu.Unlock()
	if g.handle != nil {
		C.fr_gripper_free(g.handle)
		g.handle = nil
	}
	return nil
}
