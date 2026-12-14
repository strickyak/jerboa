//go:build windows

// Adapted from github.com/jacobsa/go-serial and strickyak's tether open_windows.go.
// Supports Windows x64 (windows/amd64) and Windows ARM64 (windows/arm64).
// See serial.LICENSE (Apache License 2.0).

package serial

import (
	"fmt"
	"os"
	"sync"
	"syscall"
	"time"
	"unsafe"
)

type serialPort struct {
	f           *os.File
	fd          syscall.Handle
	rl          sync.Mutex
	wl          sync.Mutex
	ro          *syscall.Overlapped
	wo          *syscall.Overlapped
	opts        OpenOptions
	dtrAsserted bool
	rtsAsserted bool
	readTimeout time.Duration
}

type structDCB struct {
	DCBlength, BaudRate                            uint32
	flags                                          [4]byte
	wReserved, XonLim, XoffLim                     uint16
	ByteSize, Parity, StopBits                     byte
	XonChar, XoffChar, ErrorChar, EofChar, EvtChar byte
	wReserved1                                     uint16
}

type structTimeouts struct {
	ReadIntervalTimeout         uint32
	ReadTotalTimeoutMultiplier  uint32
	ReadTotalTimeoutConstant    uint32
	WriteTotalTimeoutMultiplier uint32
	WriteTotalTimeoutConstant   uint32
}

const (
	winSETRTS   = 3
	winCLRRTS   = 4
	winSETDTR   = 5
	winCLRDTR   = 6
	winSETBREAK = 8
	winCLRBREAK = 9

	winPURGE_TXABORT = 0x0001
	winPURGE_RXABORT = 0x0002
	winPURGE_TXCLEAR = 0x0004
	winPURGE_RXCLEAR = 0x0008
)

var (
	kernel32                = syscall.NewLazyDLL("kernel32.dll")
	procSetCommState        = kernel32.NewProc("SetCommState")
	procSetCommTimeouts     = kernel32.NewProc("SetCommTimeouts")
	procSetCommMask         = kernel32.NewProc("SetCommMask")
	procSetupComm           = kernel32.NewProc("SetupComm")
	procGetOverlappedResult = kernel32.NewProc("GetOverlappedResult")
	procCreateEventW        = kernel32.NewProc("CreateEventW")
	procResetEvent          = kernel32.NewProc("ResetEvent")
	procEscapeCommFunction  = kernel32.NewProc("EscapeCommFunction")
	procPurgeComm           = kernel32.NewProc("PurgeComm")
)

func openInternal(options OpenOptions) (Port, error) {
	portName := options.PortName
	if len(portName) > 0 && portName[0] != '\\' {
		portName = "\\\\.\\" + portName
	}

	shareMode := uint32(0)
	if options.NonExclusive {
		shareMode = syscall.FILE_SHARE_READ | syscall.FILE_SHARE_WRITE
	}

	namePtr, err := syscall.UTF16PtrFromString(portName)
	if err != nil {
		return nil, err
	}
	h, err := syscall.CreateFile(
		namePtr,
		syscall.GENERIC_READ|syscall.GENERIC_WRITE,
		shareMode,
		nil,
		syscall.OPEN_EXISTING,
		syscall.FILE_ATTRIBUTE_NORMAL|syscall.FILE_FLAG_OVERLAPPED,
		0,
	)
	if err != nil {
		return nil, err
	}
	f := os.NewFile(uintptr(h), portName)
	defer func() {
		if err != nil {
			f.Close()
		}
	}()

	port := &serialPort{
		f:           f,
		fd:          h,
		opts:        options,
		dtrAsserted: false,
		rtsAsserted: false,
		readTimeout: time.Duration(options.InterCharacterTimeout) * time.Millisecond,
	}

	if err = port.applyCommState(); err != nil {
		return nil, err
	}
	if err = setupComm(h, 4096, 4096); err != nil {
		return nil, err
	}
	if err = port.applyCommTimeouts(); err != nil {
		return nil, err
	}
	if err = setCommMask(h); err != nil {
		return nil, err
	}

	ro, err := newOverlapped()
	if err != nil {
		return nil, err
	}
	wo, err := newOverlapped()
	if err != nil {
		_ = syscall.CloseHandle(ro.HEvent)
		return nil, err
	}
	port.ro = ro
	port.wo = wo

	return port, nil
}

func (p *serialPort) Close() error {
	if p.ro != nil && p.ro.HEvent != 0 {
		_ = syscall.CloseHandle(p.ro.HEvent)
	}
	if p.wo != nil && p.wo.HEvent != 0 {
		_ = syscall.CloseHandle(p.wo.HEvent)
	}
	return p.f.Close()
}

func (p *serialPort) Write(buf []byte) (int, error) {
	p.wl.Lock()
	defer p.wl.Unlock()

	if err := resetEvent(p.wo.HEvent); err != nil {
		return 0, err
	}
	var n uint32
	err := syscall.WriteFile(p.fd, buf, &n, p.wo)
	if err != nil && err != syscall.ERROR_IO_PENDING {
		return int(n), err
	}
	return getOverlappedResult(p.fd, p.wo)
}

func (p *serialPort) Read(buf []byte) (int, error) {
	if p == nil || p.f == nil {
		return 0, fmt.Errorf("invalid port on read")
	}

	p.rl.Lock()
	defer p.rl.Unlock()

	if err := resetEvent(p.ro.HEvent); err != nil {
		return 0, err
	}
	var done uint32
	err := syscall.ReadFile(p.fd, buf, &done, p.ro)
	if err != nil && err != syscall.ERROR_IO_PENDING {
		return int(done), err
	}
	n, err := getOverlappedResult(p.fd, p.ro)
	if err == nil && n == 0 {
		return 0, ErrTimeout
	}
	return n, err
}

func (p *serialPort) SetReadTimeout(d time.Duration) error {
	p.readTimeout = d
	return p.applyCommTimeouts()
}

func (p *serialPort) escapeComm(fn uintptr) error {
	r, _, err := procEscapeCommFunction.Call(uintptr(p.fd), fn)
	if r == 0 {
		return err
	}
	return nil
}

func (p *serialPort) SetDTR(asserted bool) error {
	fn := uintptr(winCLRDTR)
	if asserted {
		fn = winSETDTR
	}
	if err := p.escapeComm(fn); err != nil {
		return err
	}
	p.dtrAsserted = asserted
	return nil
}

func (p *serialPort) SetRTS(asserted bool) error {
	fn := uintptr(winCLRRTS)
	if asserted {
		fn = winSETRTS
	}
	if err := p.escapeComm(fn); err != nil {
		return err
	}
	p.rtsAsserted = asserted
	return nil
}

func (p *serialPort) SetBreak(on bool) error {
	fn := uintptr(winCLRBREAK)
	if on {
		fn = winSETBREAK
	}
	return p.escapeComm(fn)
}

func (p *serialPort) SetBaudRate(baud uint) error {
	p.opts.BaudRate = baud
	return p.applyCommState()
}

func (p *serialPort) Flush() error {
	flags := uintptr(winPURGE_TXABORT | winPURGE_RXABORT | winPURGE_TXCLEAR | winPURGE_RXCLEAR)
	r, _, err := procPurgeComm.Call(uintptr(p.fd), flags)
	if r == 0 {
		return err
	}
	return nil
}

func (p *serialPort) applyCommState() error {
	var params structDCB
	params.DCBlength = uint32(unsafe.Sizeof(params))

	params.flags[0] = 0x01 // fBinary
	if p.dtrAsserted {
		params.flags[0] |= 0x10 // fDtrControl = DTR_CONTROL_ENABLE
	}
	if p.opts.ParityMode != PARITY_NONE {
		params.flags[0] |= 0x02 // fParity
		params.Parity = byte(p.opts.ParityMode)
	}
	if p.opts.StopBits == 1 {
		params.StopBits = 0
	} else if p.opts.StopBits == 2 {
		params.StopBits = 2
	}

	params.BaudRate = uint32(p.opts.BaudRate)
	params.ByteSize = byte(p.opts.DataBits)

	if p.opts.RTSCTSFlowControl {
		params.flags[0] |= 0x04 // fOutxCtsFlow
		params.flags[1] |= 0x20 // fRtsControl = RTS_CONTROL_HANDSHAKE
	} else if p.rtsAsserted {
		params.flags[1] |= 0x10 // fRtsControl = RTS_CONTROL_ENABLE
	}

	r, _, err := procSetCommState.Call(uintptr(p.fd), uintptr(unsafe.Pointer(&params)))
	if r == 0 {
		return err
	}
	return nil
}

func (p *serialPort) applyCommTimeouts() error {
	var timeouts structTimeouts
	const maxDWORD = 1<<32 - 1
	ms := uint32(p.readTimeout.Milliseconds())
	if ms == 0 {
		ms = 200
	}
	// Wait up to ms for at least 1 byte, or return immediately with queued bytes.
	timeouts.ReadIntervalTimeout = maxDWORD
	timeouts.ReadTotalTimeoutMultiplier = maxDWORD
	timeouts.ReadTotalTimeoutConstant = ms

	r, _, err := procSetCommTimeouts.Call(uintptr(p.fd), uintptr(unsafe.Pointer(&timeouts)))
	if r == 0 {
		return err
	}
	return nil
}

func setupComm(h syscall.Handle, in, out int) error {
	r, _, err := procSetupComm.Call(uintptr(h), uintptr(in), uintptr(out))
	if r == 0 {
		return err
	}
	return nil
}

func setCommMask(h syscall.Handle) error {
	const evRxChar = 0x0001
	r, _, err := procSetCommMask.Call(uintptr(h), evRxChar)
	if r == 0 {
		return err
	}
	return nil
}

func resetEvent(h syscall.Handle) error {
	r, _, err := procResetEvent.Call(uintptr(h))
	if r == 0 {
		return err
	}
	return nil
}

func newOverlapped() (*syscall.Overlapped, error) {
	var overlapped syscall.Overlapped
	r, _, err := procCreateEventW.Call(0, 1, 0, 0)
	if r == 0 {
		return nil, err
	}
	overlapped.HEvent = syscall.Handle(r)
	return &overlapped, nil
}

func getOverlappedResult(h syscall.Handle, overlapped *syscall.Overlapped) (int, error) {
	var n uint32
	r, _, err := procGetOverlappedResult.Call(
		uintptr(h),
		uintptr(unsafe.Pointer(overlapped)),
		uintptr(unsafe.Pointer(&n)),
		1,
	)
	if r == 0 {
		return int(n), err
	}
	return int(n), nil
}
