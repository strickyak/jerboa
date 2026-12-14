//go:build !linux && !darwin && !windows

package serial

import (
	"fmt"
	"runtime"
)

func openInternal(options OpenOptions) (Port, error) {
	return nil, fmt.Errorf("serial port support not implemented on %s/%s", runtime.GOOS, runtime.GOARCH)
}
