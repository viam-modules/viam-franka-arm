package arm

import (
	"context"
	"errors"
	"testing"
	"time"
)

// blockingMove returns a move that blocks until stop is called (returning an
// error, like libfranka's interrupted move) or done is closed (returning nil).
func blockingMove() (move func() error, stop func() error, started, done chan struct{}) {
	started, done = make(chan struct{}), make(chan struct{})
	stopped := make(chan struct{}, 1)
	move = func() error {
		close(started)
		select {
		case <-stopped:
			return errors.New("move did not reach target")
		case <-done:
			return nil
		}
	}
	stop = func() error {
		select {
		case stopped <- struct{}{}:
		default:
		}
		return nil
	}
	return move, stop, started, done
}

func TestMotionContextCancel(t *testing.T) {
	var m gripperMotion
	move, stop, started, _ := blockingMove()
	ctx, cancel := context.WithCancel(context.Background())
	errCh := make(chan error)
	go func() { errCh <- m.do(ctx, move, stop) }()
	<-started
	if !m.moving.Load() {
		t.Fatal("moving should be true during the move")
	}
	cancel()
	if err := <-errCh; !errors.Is(err, context.Canceled) {
		t.Fatalf("got %v, want context.Canceled", err)
	}
	if m.moving.Load() {
		t.Fatal("moving should be false after the move")
	}
}

func TestMotionCancelInterrupts(t *testing.T) {
	var m gripperMotion
	move, stop, started, _ := blockingMove()
	errCh := make(chan error)
	go func() { errCh <- m.do(context.Background(), move, stop) }()
	<-started
	m.cancel()
	if err := <-errCh; !errors.Is(err, context.Canceled) {
		t.Fatalf("got %v, want context.Canceled", err)
	}
}

func TestMotionSupersede(t *testing.T) {
	var m gripperMotion
	moveA, stopA, startedA, _ := blockingMove()
	moveB, stopB, startedB, doneB := blockingMove()
	errA, errB := make(chan error), make(chan error)
	go func() { errA <- m.do(context.Background(), moveA, stopA) }()
	<-startedA
	go func() { errB <- m.do(context.Background(), moveB, stopB) }()
	if err := <-errA; !errors.Is(err, context.Canceled) {
		t.Fatalf("older motion: got %v, want context.Canceled", err)
	}
	<-startedB
	select {
	case err := <-errB:
		t.Fatalf("newer motion returned early: %v", err)
	case <-time.After(50 * time.Millisecond):
	}
	close(doneB)
	if err := <-errB; err != nil {
		t.Fatalf("newer motion: %v", err)
	}
}

func TestMotionMoveError(t *testing.T) {
	var m gripperMotion
	want := errors.New("boom")
	err := m.do(context.Background(), func() error { return want }, func() error { return nil })
	if !errors.Is(err, want) {
		t.Fatalf("got %v, want %v", err, want)
	}
}
