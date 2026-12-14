//go:build windows

package serial

import (
	"sort"

	"golang.org/x/sys/windows/registry"
)

// DiscoverPorts enumerates active Windows COM ports from HKLM\HARDWARE\DEVICEMAP\SERIALCOMM.
func DiscoverPorts() []string {
	k, err := registry.OpenKey(registry.LOCAL_MACHINE, `HARDWARE\DEVICEMAP\SERIALCOMM`, registry.QUERY_VALUE)
	if err != nil {
		return nil
	}
	defer k.Close()

	names, err := k.ReadValueNames(-1)
	if err != nil {
		return nil
	}
	var out []string
	for _, name := range names {
		val, _, err := k.GetStringValue(name)
		if err == nil && val != "" {
			out = append(out, val)
		}
	}
	sort.Strings(out)
	return out
}
