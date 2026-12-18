package nav_test

import (
	"testing"

	"github.com/trogonengine/core/exact/exacttest"
)

// The same queries and steps give the same bits on every processor.
func TestSameOnEveryProcessor(t *testing.T) { exacttest.Check(t, []string{"."}) }
