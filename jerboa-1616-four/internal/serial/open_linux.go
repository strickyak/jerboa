//go:build linux

// Adapted from github.com/jacobsa/go-serial and strickyak's tether open_linux.go.
// Supports Intel/AMD Linux (amd64/386) and Raspberry Pi Linux (arm64/arm).
// See serial.LICENSE (Apache License 2.0).

package serial

import (
	"errors"
	"os"
	"path/filepath"
	"strings"
	"syscall"
	"time"
	"unsafe"

	"golang.org/x/sys/unix"
)

const (
	kTCSETS2 = unix.TCSETS2
	kBOTHER  = unix.BOTHER
	kNCCS    = 19
)

type cc_t byte
type speed_t uint32
type tcflag_t uint32

type termios2 struct {
	c_iflag  tcflag_t
	c_oflag  tcflag_t
	c_cflag  tcflag_t
	c_lflag  tcflag_t
	c_line   cc_t
	c_cc     [kNCCS]cc_t
	c_ispeed speed_t
	c_ospeed speed_t
}

const (
	sER_RS485_ENABLED        = (1 << 0)
	sER_RS485_RTS_ON_SEND    = (1 << 1)
	sER_RS485_RTS_AFTER_SEND = (1 << 2)
	sER_RS485_RX_DURING_TX   = (1 << 4)
	tIOCSRS485               = 0x542F
)

type serial_rs485 struct {
	flags                 uint32
	delay_rts_before_send uint32
	delay_rts_after_send  uint32
	padding               [5]uint32
}

func makeTermios2(options OpenOptions) (*termios2, error) {
	vtime := uint(round(float64(options.InterCharacterTimeout)/100.0) * 100)
	vmin := options.MinimumReadSize

	if vmin == 0 && vtime < 100 {
		return nil, errors.New("invalid values for InterCharacterTimeout and MinimumReadSize")
	}
	if vtime > 25500 {
		return nil, errors.New("invalid value for InterCharacterTimeout")
	}

	ccOpts := [kNCCS]cc_t{}
	ccOpts[syscall.VTIME] = cc_t(vtime / 100)
	ccOpts[syscall.VMIN] = cc_t(vmin)

	// Note: HUPCL is intentionally omitted from c_cflag so closing the port
	// does not automatically toggle DTR/RTS and clock garbage into the 74HC595.
	t2 := &termios2{
		c_cflag:  syscall.CLOCAL | syscall.CREAD | kBOTHER,
		c_ispeed: speed_t(options.BaudRate),
		c_ospeed: speed_t(options.BaudRate),
		c_cc:     ccOpts,
	}

	switch options.StopBits {
	case 1:
	case 2:
		t2.c_cflag |= syscall.CSTOPB
	default:
		return nil, errors.New("invalid setting for StopBits")
	}

	switch options.ParityMode {
	case PARITY_NONE:
	case PARITY_ODD:
		t2.c_cflag |= syscall.PARENB | syscall.PARODD
	case PARITY_EVEN:
		t2.c_cflag |= syscall.PARENB
	default:
		return nil, errors.New("invalid setting for ParityMode")
	}

	switch options.DataBits {
	case 5:
		t2.c_cflag |= syscall.CS5
	case 6:
		t2.c_cflag |= syscall.CS6
	case 7:
		t2.c_cflag |= syscall.CS7
	case 8:
		t2.c_cflag |= syscall.CS8
	default:
		return nil, errors.New("invalid setting for DataBits")
	}

	if options.RTSCTSFlowControl {
		t2.c_cflag |= unix.CRTSCTS
	}

	return t2, nil
}

type linuxSerialFile struct {
	*os.File
	sc          syscall.RawConn
	opts        OpenOptions
	clearExcl   bool
	readTimeout time.Duration
}

func (f *linuxSerialFile) ioctlVal(req uintptr, arg uintptr) error {
	var errno syscall.Errno
	if err := f.sc.Control(func(fd uintptr) {
		_, _, errno = syscall.Syscall(syscall.SYS_IOCTL, fd, req, arg)
	}); err != nil {
		return err
	}
	if errno != 0 {
		return os.NewSyscallError("SYS_IOCTL", errno)
	}
	return nil
}

func (f *linuxSerialFile) Read(buf []byte) (int, error) {
	if f.readTimeout > 0 {
		if err := f.File.SetReadDeadline(time.Now().Add(f.readTimeout)); err == nil {
			n, rerr := f.File.Read(buf)
			if errors.Is(rerr, os.ErrDeadlineExceeded) {
				return n, ErrTimeout
			}
			return n, rerr
		}
		// Fallback to poll(2) if the underlying fd does not support Go's epoll deadline.
		var n int
		var readErr error
		err := f.sc.Control(func(fd uintptr) {
			pfd := []unix.PollFd{{Fd: int32(fd), Events: unix.POLLIN}}
			ms := int(f.readTimeout.Milliseconds())
			if ms <= 0 {
				ms = 1
			}
			ready, perr := unix.Poll(pfd, ms)
			if perr != nil {
				readErr = perr
				return
			}
			if ready == 0 {
				readErr = ErrTimeout
				return
			}
			n, readErr = unix.Read(int(fd), buf)
		})
		if err != nil {
			return 0, err
		}
		return n, readErr
	}
	return f.File.Read(buf)
}

func (f *linuxSerialFile) SetReadTimeout(d time.Duration) error {
	f.readTimeout = d
	return nil
}

func (f *linuxSerialFile) SetDTR(asserted bool) error {
	req := uintptr(unix.TIOCMBIC)
	if asserted {
		req = uintptr(unix.TIOCMBIS)
	}
	bit := int32(unix.TIOCM_DTR)
	return f.ioctlVal(req, uintptr(unsafe.Pointer(&bit)))
}

func (f *linuxSerialFile) SetRTS(asserted bool) error {
	req := uintptr(unix.TIOCMBIC)
	if asserted {
		req = uintptr(unix.TIOCMBIS)
	}
	bit := int32(unix.TIOCM_RTS)
	return f.ioctlVal(req, uintptr(unsafe.Pointer(&bit)))
}

func (f *linuxSerialFile) SetBreak(on bool) error {
	req := uintptr(unix.TIOCCBRK)
	if on {
		req = uintptr(unix.TIOCSBRK)
	}
	return f.ioctlVal(req, 0)
}

func (f *linuxSerialFile) SetBaudRate(baud uint) error {
	next := f.opts
	next.BaudRate = baud
	t2, err := makeTermios2(next)
	if err != nil {
		return err
	}
	if err := f.ioctlVal(kTCSETS2, uintptr(unsafe.Pointer(t2))); err != nil {
		return err
	}
	f.opts = next
	return nil
}

func (f *linuxSerialFile) Flush() error {
	return f.ioctlVal(unix.TCFLSH, uintptr(unix.TCIOFLUSH))
}

func (f *linuxSerialFile) Close() error {
	if f.clearExcl {
		_ = f.ioctlVal(unix.TIOCNXCL, 0)
	}
	return f.File.Close()
}

func openInternal(options OpenOptions) (Port, error) {
	portName := options.PortName
	file, openErr := os.OpenFile(
		portName,
		syscall.O_RDWR|syscall.O_NOCTTY|syscall.O_NONBLOCK,
		0600,
	)
	if openErr != nil && !errors.Is(openErr, syscall.EBUSY) &&
		(strings.HasPrefix(portName, "/dev/ttyUSB") || strings.HasPrefix(portName, "/dev/ttyACM")) {
		prefix := "/dev/ttyUSB*"
		if strings.HasPrefix(portName, "/dev/ttyACM") {
			prefix = "/dev/ttyACM*"
		}
		if matches, _ := filepath.Glob(prefix); len(matches) == 1 {
			if m := matches[0]; m != portName {
				if f, err := os.OpenFile(m, syscall.O_RDWR|syscall.O_NOCTTY|syscall.O_NONBLOCK, 0600); err == nil {
					file = f
					openErr = nil
				}
			}
		}
	}
	if openErr != nil {
		return nil, openErr
	}

	sc, scErr := file.SyscallConn()
	if scErr != nil {
		file.Close()
		return nil, scErr
	}

	sf := &linuxSerialFile{
		File:        file,
		sc:          sc,
		opts:        options,
		clearExcl:   !options.NonExclusive,
		readTimeout: time.Duration(options.InterCharacterTimeout) * time.Millisecond,
	}

	if !options.NonExclusive {
		if err := sf.ioctlVal(unix.TIOCEXCL, 0); err != nil {
			file.Close()
			return nil, err
		}
	}

	t2, optErr := makeTermios2(options)
	if optErr != nil {
		file.Close()
		return nil, optErr
	}
	if err := sf.ioctlVal(kTCSETS2, uintptr(unsafe.Pointer(t2))); err != nil {
		file.Close()
		return nil, err
	}

	if options.Rs485Enable {
		rs485 := serial_rs485{
			flags:                 sER_RS485_ENABLED,
			delay_rts_before_send: uint32(options.Rs485DelayRtsBeforeSend),
			delay_rts_after_send:  uint32(options.Rs485DelayRtsAfterSend),
		}
		if options.Rs485RtsHighDuringSend {
			rs485.flags |= sER_RS485_RTS_ON_SEND
		}
		if options.Rs485RtsHighAfterSend {
			rs485.flags |= sER_RS485_RTS_AFTER_SEND
		}
		if err := sf.ioctlVal(tIOCSRS485, uintptr(unsafe.Pointer(&rs485))); err != nil {
			file.Close()
			return nil, err
		}
	}

	return sf, nil
}
