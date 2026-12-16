// Command jerboa communicates with and programs the five ATtiny1616
// microcontrollers (X, Y, Z, T, and D) on the jerboa-1616-four hybrid modular
// synthesizer board over its single CH340K USB-C SerialUPDI + 74HC595 + 74HC4051
// multiplexed programmer.
package main

import (
	"encoding/hex"
	"errors"
	"flag"
	"fmt"
	"os"
	"path/filepath"
	"strings"
	"time"

	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/mux"
	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/serial"
	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/updi"
	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/web"
)

func usage() {
	fmt.Fprintf(os.Stderr, `Usage: jerboa [global-flags] [command] [command-flags]

       jerboa --listen=':8080'

Commands:
  scan         Probe and inspect ATtiny1616 targets (default: all 5: X, Y, Z, T, D)
  ports        List discovered candidate CH340 / USB serial ports
  read-flash   Read Flash memory from a target (hex dump or save .hex/.bin)
  flash        Program and verify .hex or .bin firmware onto target(s)
  mode         Inspect or instantly switch Third-Gen octal mode (1..7 or r/y/g) via UPDI @ 0x3800
  erase        Perform UPDI chip erase on target(s)
  leds         Non-destructively walk R/Y/G/L/M LEDs via UPDI I/O registers (no Flash write)
  serve        Start the HTTP multi-board web programmer UI (default :8080)

Global flags:
`)
	flag.PrintDefaults()
}

func resolvePort(explicit string) (string, error) {
	if explicit != "" {
		return explicit, nil
	}
	candidates := serial.DiscoverPorts()
	if len(candidates) == 0 {
		return "", errors.New("no serial ports discovered; pass -port explicitly (e.g. -port /dev/ttyUSB0 or -port COM3)")
	}
	return candidates[0], nil
}

func openBoard(portFlag string, baud uint) (string, serial.Port, *mux.Selector, *updi.Client, error) {
	portName, err := resolvePort(portFlag)
	if err != nil {
		return "", nil, nil, nil, err
	}
	opts := updi.DefaultSerialOptions(portName, baud)
	port, err := serial.Open(opts)
	if err != nil {
		return portName, nil, nil, nil, fmt.Errorf("open %s: %w", portName, err)
	}
	sel := mux.NewSelector(port)
	client := updi.NewClient(port, baud)
	return portName, port, sel, client, nil
}

func cmdPorts() error {
	ports := serial.DiscoverPorts()
	if len(ports) == 0 {
		fmt.Println("No candidate serial ports discovered.")
		return nil
	}
	for i, p := range ports {
		extra := ""
		if realPath, err := filepath.EvalSymlinks(p); err == nil && realPath != p {
			extra = fmt.Sprintf(" -> %s", realPath)
		}
		mark := " "
		if i == 0 {
			mark = "*"
		}
		fmt.Printf("%s %s%s\n", mark, p, extra)
	}
	return nil
}

func cmdScan(portFlag string, baud uint, args []string) error {
	fs := flag.NewFlagSet("scan", flag.ExitOnError)
	targetSpec := fs.String("target", "ALL", "Target(s) to scan: ALL, or X,Y,Z,T,D")
	fullBlank := fs.Bool("full-blank", false, "Read full 16 KiB Flash per chip to verify 100% blank")
	skipIdleTest := fs.Bool("skip-idle-check", false, "Skip initial 74HC4051 IDLE isolation check")
	if err := fs.Parse(args); err != nil {
		return err
	}

	targets, err := mux.ParseTargets(*targetSpec)
	if err != nil {
		return err
	}

	portName, port, sel, client, err := openBoard(portFlag, baud)
	if err != nil {
		return err
	}
	defer func() {
		_ = sel.Deselect()
		_ = port.Close()
	}()

	realInfo := ""
	if realPath, err := filepath.EvalSymlinks(portName); err == nil && realPath != portName {
		realInfo = fmt.Sprintf(" (%s)", realPath)
	}
	fmt.Printf("Port: %s%s @ %d 8E2\n", portName, realInfo, baud)

	// 1. Verify CH340K 1-wire loopback and 74HC4051 /E isolation in TargetIdle.
	if !*skipIdleTest {
		if err := sel.Deselect(); err != nil {
			return fmt.Errorf("select IDLE: %w", err)
		}
		if err := client.CheckLoopback(); err != nil {
			return fmt.Errorf("CH340K 4.7k 1-wire loopback check failed: %w", err)
		}
		// With 4051 disabled (/E = HIGH), LDCS(STATUSA) should NOT get a target response.
		_, idleErr := client.LDCS(updi.CS_STATUSA)
		if idleErr == nil {
			fmt.Printf("Idle check: 1-wire loopback OK (warning: unexpected byte received while mux IDLE)\n")
		} else {
			fmt.Printf("Idle check: CH340K 4.7k 1-wire TX->RX loopback OK; 74HC4051 /E isolation OK\n")
		}
	}
	fmt.Println()

	type scanResult struct {
		target  mux.Target
		info    updi.DeviceInfo
		pressed bool
		err     error
	}
	results := make([]scanResult, 0, len(targets))
	serialSet := make(map[string]mux.Target)
	duplicateSerials := false
	failCount := 0

	for _, t := range targets {
		if err := sel.Select(t); err != nil {
			return fmt.Errorf("mux select %s: %w", t, err)
		}
		if t == mux.TargetIdle {
			err := client.CheckLoopback()
			results = append(results, scanResult{target: t, err: err})
			continue
		}

		info, err := client.InspectATtiny1616(*fullBlank)
		var pressed bool
		if err == nil {
			// Also sample PUSH button state if desired? InspectATtiny1616 already left NVMProg;
			// keep scan super clean and fast.
			ser := info.SerialHex()
			if prev, exists := serialSet[ser]; exists && prev != t {
				duplicateSerials = true
			}
			serialSet[ser] = t
		} else {
			failCount++
		}
		results = append(results, scanResult{target: t, info: info, pressed: pressed, err: err})
	}

	fmt.Printf("%-3s  %-10s  %-7s  %-20s  %-8s  %-6s  %-8s  %-17s\n",
		"TGT", "DEVICE", "REV", "UNIQUE SERIAL (80b)", "OSC/PIN", "FLASH", "LOCK", "SIB")
	fmt.Println(strings.Repeat("-", 93))

	for _, r := range results {
		if r.err != nil {
			fmt.Printf("%-3s  ERROR: %v\n", r.target, r.err)
			continue
		}
		if r.target == mux.TargetIdle {
			fmt.Printf("%-3s  (mux isolated, loopback OK)\n", r.target)
			continue
		}
		d := r.info
		flashState := "PROGD"
		if d.FlashBlank {
			if *fullBlank {
				flashState = "BLANK*"
			} else {
				flashState = "BLANK"
			}
		}
		lockState := fmt.Sprintf("0x%02X", d.Fuses.LOCKBIT)
		if d.Fuses.Unlocked() {
			lockState = "UNLOCK"
		}
		oscPin := fmt.Sprintf("%s/%s", d.Fuses.OscFreqDesc(), d.Fuses.ResetPinDesc())
		fmt.Printf("%-3s  %-10s  %-7s  %-20s  %-8s  %-6s  %-8s  %-17s\n",
			r.target,
			d.DeviceName,
			d.SiliconRev(),
			d.SerialHex(),
			oscPin,
			flashState,
			lockState,
			d.SIB.String,
		)
	}

	fmt.Println()
	for _, r := range results {
		if r.err != nil || r.target == mux.TargetIdle {
			continue
		}
		d := r.info
		f := d.Fuses
		fmt.Printf("[%s] %s\n", r.target, r.target.Role())
		fmt.Printf("    Signature : %02X %02X %02X (%s), Silicon Rev %s, UPDI Rev %d\n",
			d.DeviceID[0], d.DeviceID[1], d.DeviceID[2], d.DeviceName, d.SiliconRev(), d.UPDIRev)
		fmt.Printf("    SerialNum : %s  OscCal16M=[%02X %02X] OscCal20M=[%02X %02X]\n",
			d.SerialHex(), d.OscCal16M[0], d.OscCal16M[1], d.OscCal20M[0], d.OscCal20M[1])
		fmt.Printf("    Fuses     : WDT=%02X BOD=%02X OSC=%02X(%s) TCD0=%02X SYSCFG0=%02X(%s) SYSCFG1=%02X APPEND=%02X BOOTEND=%02X LOCK=%02X\n",
			f.WDTCFG, f.BODCFG, f.OSCCFG, f.OscFreqDesc(), f.TCD0CFG, f.SYSCFG0, f.ResetPinDesc(),
			f.SYSCFG1, f.APPEND, f.BOOTEND, f.LOCKBIT)
		fmt.Printf("    Flash@8000: % X\n", d.FlashHead[:])
	}

	fmt.Println()
	if failCount > 0 {
		return fmt.Errorf("%d/%d targets failed to respond", failCount, len(targets))
	}
	if len(targets) > 1 {
		if duplicateSerials {
			return fmt.Errorf("WARNING: duplicate serial numbers seen across targets (check mux shifting!)")
		}
		fmt.Printf("SUCCESS: %d/%d ATtiny1616 targets responded with %d distinct factory serial numbers.\n",
			len(targets), len(targets), len(serialSet))
	}
	return nil
}

func cmdReadFlash(portFlag string, baud uint, args []string) error {
	fs := flag.NewFlagSet("read-flash", flag.ExitOnError)
	targetStr := fs.String("target", "X", "Single target to read (X, Y, Z, T, or D)")
	offsetStr := fs.String("addr", "0", "Byte offset within 16 KiB Flash (0..0x3FFF)")
	lengthStr := fs.String("len", "256", "Number of bytes to read (1..16384)")
	outFile := fs.String("out", "", "Optional output path (.hex for Intel HEX, otherwise raw binary)")
	if err := fs.Parse(args); err != nil {
		return err
	}

	target, err := mux.ParseTarget(*targetStr)
	if err != nil || target == mux.TargetIdle {
		return fmt.Errorf("specify a valid MCU target (X, Y, Z, T, or D)")
	}
	off64, err := updi.ParseUintAuto(*offsetStr)
	if err != nil {
		return fmt.Errorf("invalid -addr: %w", err)
	}
	len64, err := updi.ParseUintAuto(*lengthStr)
	if err != nil || len64 == 0 {
		return fmt.Errorf("invalid -len")
	}
	if off64 >= updi.FlashSize {
		off64 -= updi.AddrFLASH
	}
	if off64+len64 > updi.FlashSize {
		return fmt.Errorf("range 0x%X + %d exceeds 16 KiB Flash", off64, len64)
	}

	_, port, sel, client, err := openBoard(portFlag, baud)
	if err != nil {
		return err
	}
	defer func() {
		_ = sel.Deselect()
		_ = port.Close()
	}()

	if err := sel.Select(target); err != nil {
		return err
	}
	if _, err := client.InitSession(); err != nil {
		return err
	}
	if err := client.EnterNVMProg(); err != nil {
		return err
	}
	defer func() { _ = client.LeaveNVMProg() }()

	data, err := client.ReadBytes(uint16(updi.AddrFLASH+off64), int(len64))
	if err != nil {
		return err
	}

	if *outFile != "" {
		ext := strings.ToLower(filepath.Ext(*outFile))
		if ext == ".hex" || ext == ".ihex" {
			txt := updi.FormatIntelHex(uint16(off64), data)
			if err := os.WriteFile(*outFile, []byte(txt), 0644); err != nil {
				return err
			}
		} else {
			if err := os.WriteFile(*outFile, data, 0644); err != nil {
				return err
			}
		}
		fmt.Printf("Saved %d bytes from %s Flash[0x%04X..0x%04X] to %s\n",
			len(data), target, off64, int(off64)+len(data)-1, *outFile)
		return nil
	}

	fmt.Print(hex.Dump(data))
	return nil
}

func cmdFlash(portFlag string, baud uint, args []string) error {
	fs := flag.NewFlagSet("flash", flag.ExitOnError)
	targetSpec := fs.String("target", "", "Target(s) to program: X, Y, Z, T, D (or comma-separated)")
	modeSpec := fs.String("mode", "", "Optional initial Third-Gen octal mode (1..7 or r/y/g)")
	noVerify := fs.Bool("no-verify", false, "Skip readback verification")
	if err := fs.Parse(args); err != nil {
		return err
	}
	if *targetSpec == "" || fs.NArg() != 1 {
		return errors.New("usage: jerboa flash -target <X|Y|Z|T|D> [-mode <1..7|r/y/g>] <firmware.hex|firmware.bin>")
	}

	var initMode uint8
	var initModTag uint8
	if strings.TrimSpace(*modeSpec) != "" {
		m, err := updi.ParseOctalMode(*modeSpec)
		if err != nil {
			return err
		}
		initMode = m
		if cat, cErr := web.LoadCatalog(""); cErr == nil {
			for _, e := range cat.Entries {
				if e.Generation == 3 && strings.HasSuffix(filepath.ToSlash(fs.Arg(0)), e.ID) {
					initModTag = e.ModuleTag
					break
				}
			}
		}
	}

	targets, err := mux.ParseTargets(*targetSpec)
	if err != nil {
		return err
	}
	fwPath := fs.Arg(0)
	baseOff, image, err := updi.LoadFirmwareFile(fwPath)
	if err != nil {
		return fmt.Errorf("load %s: %w", fwPath, err)
	}

	_, port, sel, client, err := openBoard(portFlag, baud)
	if err != nil {
		return err
	}
	defer func() {
		_ = sel.Deselect()
		_ = port.Close()
	}()

	for _, t := range targets {
		if t == mux.TargetIdle {
			continue
		}
		start := time.Now()
		fmt.Printf("[%s] Selecting & unlocking ATtiny1616...\n", t)
		if err := sel.Select(t); err != nil {
			return err
		}
		if _, err := client.InitSession(); err != nil {
			return fmt.Errorf("[%s] init: %w", t, err)
		}
		if err := client.EnterNVMProg(); err != nil {
			return fmt.Errorf("[%s] unlock: %w", t, err)
		}
		sig, err := client.ReadBytes(updi.AddrSIGROWDevID, 3)
		if err != nil {
			_ = client.LeaveNVMProg()
			return err
		}
		var sigArr [3]uint8
		copy(sigArr[:], sig)
		if sigArr != updi.ATtiny1616Signature {
			_ = client.LeaveNVMProg()
			return fmt.Errorf("[%s] unexpected signature %02X %02X %02X", t, sig[0], sig[1], sig[2])
		}

		fmt.Printf("[%s] Writing %d bytes at Flash +0x%04X (verify=%v)...\n",
			t, len(image), baseOff, !*noVerify)
		err = client.WriteFlash(baseOff, image, !*noVerify)
		if err == nil && initMode != 0 {
			if initModTag != 0 {
				err = client.SeedMailboxInNVMProg(initMode, initModTag)
			} else {
				err = client.STS8(updi.AddrUPDIReqMode, initMode)
			}
		}
		leaveErr := client.LeaveNVMProg()
		if err != nil {
			return fmt.Errorf("[%s] flash failed: %w", t, err)
		}
		if leaveErr != nil {
			return fmt.Errorf("[%s] leave NVMProg: %w", t, leaveErr)
		}
		fmt.Printf("[%s] Done in %s.\n", t, time.Since(start).Round(time.Millisecond))
	}
	return nil
}

func cmdErase(portFlag string, baud uint, args []string) error {
	fs := flag.NewFlagSet("erase", flag.ExitOnError)
	targetSpec := fs.String("target", "", "Target(s) to chip-erase: X, Y, Z, T, D, or ALL")
	if err := fs.Parse(args); err != nil {
		return err
	}
	if *targetSpec == "" {
		return errors.New("usage: jerboa erase -target <X|Y|Z|T|D|ALL>")
	}
	targets, err := mux.ParseTargets(*targetSpec)
	if err != nil {
		return err
	}

	_, port, sel, client, err := openBoard(portFlag, baud)
	if err != nil {
		return err
	}
	defer func() {
		_ = sel.Deselect()
		_ = port.Close()
	}()

	for _, t := range targets {
		if t == mux.TargetIdle {
			continue
		}
		fmt.Printf("[%s] Performing UPDI Chip Erase...\n", t)
		if err := sel.Select(t); err != nil {
			return err
		}
		if _, err := client.InitSession(); err != nil {
			return fmt.Errorf("[%s] init: %w", t, err)
		}
		if err := client.ChipErase(); err != nil {
			return fmt.Errorf("[%s] chip erase: %w", t, err)
		}
		_ = client.LeaveNVMProg()
		fmt.Printf("[%s] Erased.\n", t)
	}
	return nil
}

func cmdLEDs(portFlag string, baud uint, args []string) error {
	fs := flag.NewFlagSet("leds", flag.ExitOnError)
	targetSpec := fs.String("target", "X,Y,Z,T", "Voice channel target(s) to walk LEDs on")
	stepMS := fs.Int("ms", 150, "Dwell time per LED in milliseconds")
	if err := fs.Parse(args); err != nil {
		return err
	}
	targets, err := mux.ParseTargets(*targetSpec)
	if err != nil {
		return err
	}

	_, port, sel, client, err := openBoard(portFlag, baud)
	if err != nil {
		return err
	}
	defer func() {
		_ = sel.Deselect()
		_ = port.Close()
	}()

	dwell := time.Duration(*stepMS) * time.Millisecond
	steps := []struct {
		name               string
		r, y, g, wl, wm    bool
	}{
		{"RED", true, false, false, false, false},
		{"YELLOW", false, true, false, false, false},
		{"GREEN", false, false, true, false, false},
		{"WHITE-L", false, false, false, true, false},
		{"WHITE-M", false, false, false, false, true},
		{"OFF", false, false, false, false, false},
	}

	for _, t := range targets {
		if t == mux.TargetIdle || t == mux.TargetD {
			continue
		}
		fmt.Printf("[%s] Walking R -> Y -> G -> L -> M LEDs via UPDI I/O (Flash untouched)...\n", t)
		if err := sel.Select(t); err != nil {
			return err
		}
		if _, err := client.InitSession(); err != nil {
			return err
		}
		if err := client.EnterNVMProg(); err != nil {
			return err
		}
		for _, s := range steps {
			if err := client.SetChannelLEDs(s.r, s.y, s.g, s.wl, s.wm); err != nil {
				_ = client.LeaveNVMProg()
				return err
			}
			if s.name != "OFF" {
				time.Sleep(dwell)
			}
		}
		if err := client.LeaveNVMProg(); err != nil {
			return err
		}
	}
	return nil
}

func cmdMode(portFlag string, baud uint, args []string) error {
	fs := flag.NewFlagSet("mode", flag.ExitOnError)
	targetSpec := fs.String("target", "X", "Target(s) to inspect or switch: X, Y, Z, T (or comma-separated)")
	if err := fs.Parse(args); err != nil {
		return err
	}
	targets, err := mux.ParseTargets(*targetSpec)
	if err != nil {
		return err
	}

	var setMode uint8
	if fs.NArg() > 1 {
		return errors.New("usage: jerboa mode -target <X|Y|Z|T> [1..7|g|y|yg|r|rg|ry|ryg]")
	}
	if fs.NArg() == 1 {
		setMode, err = updi.ParseOctalMode(fs.Arg(0))
		if err != nil {
			return err
		}
	}

	_, port, sel, client, err := openBoard(portFlag, baud)
	if err != nil {
		return err
	}
	defer func() {
		_ = sel.Deselect()
		_ = port.Close()
	}()

	for _, t := range targets {
		if t == mux.TargetIdle {
			continue
		}
		if err := sel.Select(t); err != nil {
			return err
		}
		if setMode == 0 {
			if _, err := client.InitSession(); err != nil {
				return fmt.Errorf("[%s] init: %w", t, err)
			}
			mb, rErr := client.ReadMailbox()
			if rErr != nil {
				if err := client.EnterNVMProg(); err != nil {
					return fmt.Errorf("[%s] unlock: %w", t, err)
				}
				mb, rErr = client.ReadMailbox()
				_ = client.LeaveNVMProg()
				if rErr != nil {
					return fmt.Errorf("[%s] %w", t, rErr)
				}
			} else {
				_ = client.STCS(updi.CS_CTRLB, (1<<updi.CTRLB_UPDIDIS_BIT)|(1<<updi.CTRLB_CCDETDIS_BIT))
			}
			fmt.Printf("[%s] mailbox@0x3800: cur=%d (%s) req=%d magic=0x%02X modTag=%d valid=%v\n",
				t, mb.CurMode, updi.FormatLEDSpec(mb.CurMode), mb.ReqMode, mb.Magic, mb.ModTag, mb.ValidAny())
			continue
		}

		start := time.Now()
		live, err := client.SwitchThirdGenMode(setMode, 0)
		if err != nil {
			return fmt.Errorf("[%s] switch mode: %w", t, err)
		}
		fmt.Printf("[%s] Switched to mode %d (%s) in %s (live_no_reset=%v).\n",
			t, setMode, updi.FormatLEDSpec(setMode), time.Since(start).Round(time.Millisecond), live)
	}
	return nil
}

func cmdServe(listenAddr, portFlag string, baud uint, args []string) error {
	fs := flag.NewFlagSet("serve", flag.ExitOnError)
	subListen := fs.String("listen", listenAddr, "HTTP listen address (e.g. :8080 or 127.0.0.1:8080)")
	if err := fs.Parse(args); err != nil {
		return err
	}
	addr := *subListen
	if addr == "" {
		addr = ":8080"
	}
	wd, _ := os.Getwd()
	srv, err := web.NewServer(web.Config{
		ListenAddr: addr,
		PinnedPort: portFlag,
		Baud:       baud,
		WorkDir:    wd,
	})
	if err != nil {
		return err
	}
	return srv.ListenAndServe()
}

func main() {
	portFlag := flag.String("port", "", "Serial port path (auto-discovers CH340 boards if omitted)")
	baudFlag := flag.Uint("baud", 230400, "UPDI UART baud rate (8E2)")
	listenFlag := flag.String("listen", "", "Start HTTP web programmer UI on address (e.g. --listen=':8080')")
	flag.Usage = usage
	flag.Parse()

	if *listenFlag != "" && flag.NArg() == 0 {
		if err := cmdServe(*listenFlag, *portFlag, *baudFlag, nil); err != nil {
			fmt.Fprintf(os.Stderr, "Error: %v\n", err)
			os.Exit(1)
		}
		return
	}

	sub := "scan"
	subArgs := []string(nil)
	if flag.NArg() > 0 {
		sub = flag.Arg(0)
		subArgs = flag.Args()[1:]
	}

	var err error
	switch sub {
	case "scan", "probe", "info":
		err = cmdScan(*portFlag, *baudFlag, subArgs)
	case "ports", "list":
		err = cmdPorts()
	case "read-flash", "dump":
		err = cmdReadFlash(*portFlag, *baudFlag, subArgs)
	case "flash", "write":
		err = cmdFlash(*portFlag, *baudFlag, subArgs)
	case "mode":
		err = cmdMode(*portFlag, *baudFlag, subArgs)
	case "erase":
		err = cmdErase(*portFlag, *baudFlag, subArgs)
	case "leds", "blink":
		err = cmdLEDs(*portFlag, *baudFlag, subArgs)
	case "serve", "http", "web":
		err = cmdServe(*listenFlag, *portFlag, *baudFlag, subArgs)
	default:
		fmt.Fprintf(os.Stderr, "Unknown command %q\n\n", sub)
		usage()
		os.Exit(2)
	}

	if err != nil {
		fmt.Fprintf(os.Stderr, "Error: %v\n", err)
		os.Exit(1)
	}
}
