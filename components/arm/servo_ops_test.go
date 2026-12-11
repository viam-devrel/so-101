package arm

import (
	"testing"

	"github.com/stretchr/testify/assert"

	"so_arm/internal/servocmd"
	"so_arm/internal/testfake"
)

// devrel:so101:robot type-asserts this accessor; a rename would fail only on hardware.
func TestArmExposesItsBusHandle(t *testing.T) {
	h := testArmHandle(t, testfake.NewFakeTransport())
	var a any = &so101{controller: h}
	bus, ok := a.(interface{ ServoOps() servocmd.ServoOps })
	if assert.True(t, ok) {
		assert.Same(t, h, bus.ServoOps())
	}
}
