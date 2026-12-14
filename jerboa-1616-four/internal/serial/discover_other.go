//go:build !linux && !darwin && !windows

package serial

// DiscoverPorts returns nil on unsupported platforms; pass -port explicitly.
func DiscoverPorts() []string {
	return nil
}
