//go:build darwin

// Adapted from github.com/jacobsa/go-serial and strickyak's tether open_darwin.go.
// Supports macOS on Intel (darwin/amd64) and Apple Silicon (darwin/arm64).
// See serial.LICENSE (Apache License 2.0).

package serial

import (
	"errors"
	"io"
	"os"
	"syscall"
	"time"
	"unsafe"

	"golang.org/x/sys/unix"
)

type cc_t byte
type speed_t uint64
type tcflag_t uint64

const (
	kCS5        = 0x00000000
	kCS6        = 0x00000100
	kCS7        = 0x00000200
	kCS8        = 0x00000300
	kCLOCAL     = 0x00008000
	kCREAD      = 0x00000800
	kCSTOPB     = 0x00000400
	kPARENB     = 0x00001000
	kPARODD     = 0x00002000
	kCCTS_OFLOW = 0x00010000
	kCRTS_IFLOW = 0x00020000
	kCRTSCTS    = kCCTS_OFLOW | kCRTS_IFLOW

	kNCCS = 20

	kVMIN  = tcflag_t(16)
	kVTIME = tcflag_t(17)
)

const (
	kTIOCGETA    = 1078490131
	kTIOCSETA    = 2152231956
	kIOSSIOSPEED = 0x80045402
)

type termios struct {
	c_iflag  tcflag_t
	c_oflag  tcflag_t
	c_cflag  tcflag_t
	c_lflag  tcflag_t
	c_cc     [kNCCS]cc_t
	c_ispeed speed_t
	c_ospeed speed_t
}

func setTermios(fd uintptr, src *termios) error {
	r1, _, errno := syscall.Syscall(
		syscall.SYS_IOCTL,
		fd,
		uintptr(kTIOCSETA),
		uintptr(unsafe.Pointer(src)),
	)
	if errno != 0 {
		return os.NewSyscallError("SYS_IOCTL (TIOCSETA)", errno)
	}
	if r1 != 0 {
		return errors.New("unknown error from SYS_IOCTL (TIOCSETA)")
	}
	return nil
}

func convertOptions(options OpenOptions) (*termios, error) {
	var result termios

	// Note: HUPCL is intentionally left unset so close() does not pulse DTR/RTS.
	result.c_cflag |= kCLOCAL | kCREAD

	vtime := uint(round(float64(options.InterCharacterTimeout)/100.0) * 100)
	vmin := options.MinimumReadSize

	if vmin == 0 && vtime < 100 {
		return nil, errors.New("invalid values for InterCharacterTimeout and MinimumReadSize")
	}
	if vtime > 25500 {
		return nil, errors.New("invalid value for InterCharacterTimeout")
	}

	result.c_cc[kVTIME] = cc_t(vtime / 100)
	result.c_cc[kVMIN] = cc_t(vmin)

	if !IsStandardBaudRate(options.BaudRate) {
		result.c_ispeed = 14400
		result.c_ospeed = 14400
	} else {
		result.c_ispeed = speed_t(options.BaudRate)
		result.c_ospeed = speed_t(options.BaudRate)
	}

	switch options.DataBits {
	case 5:
		result.c_cflag |= kCS5
	case 6:
		result.c_cflag |= kCS6
	case 7:
		result.c_cflag |= kCS7
	case 8:
		result.c_cflag |= kCS8
	default:
		return nil, errors.New("invalid setting for DataBits")
	}

	switch options.StopBits {
	case 1:
	case 2:
		result.c_cflag |= kCSTOPB
	default:
		return nil, errors.New("invalid setting for StopBits")
	}

	switch options.ParityMode {
	case PARITY_NONE:
	case PARITY_ODD:
		result.c_cflag |= kPARENB | kPARODD
	case PARITY_EVEN:
		result.c_cflag |= kPARENB
	default:
		return nil, errors.New("invalid setting for ParityMode")
	}

	if options.RTSCTSFlowControl {
		result.c_cflag |= kCRTSCTS
	}

	return &result, nil
}

type darwinSerialFile struct {
	*os.File
	opts      OpenOptions
	clearExcl bool
}

func (f *darwinSerialFile) applyOptions(opts OpenOptions) error {
	termOpts, err := convertOptions(opts)
	if err != nil {
		return err
	}
	if err := setTermios(f.File.Fd(), termOpts); err != nil {
		return err
	}
	if !IsStandardBaudRate(opts.BaudRate) {
		baud := opts.BaudRate
		r2, _, errno2 := syscall.Syscall(
			syscall.SYS_IOCTL,
			f.File.Fd(),
			uintptr(kIOSSIOSPEED),
			uintptr(unsafe.Pointer(&baud)),
		)
		if errno2 != 0 {
			return os.NewSyscallError("SYS_IOCTL (IOSSIOSPEED)", errno2)
		}
		if r2 != 0 {
			return errors.New("unknown error from SYS_IOCTL (IOSSIOSPEED)")
		}
	}
	f.opts = opts
	return nil
}

func (f *darwinSerialFile) Read(buf []byte) (int, error) {
	n, err := f.File.Read(buf)
	// On blocking POSIX fds with VMIN=0, VTIME>0, a kernel read(2) timeout returns 0,
	// which os.File translates to io.EOF. Translate that to ErrTimeout.
	if n == 0 && errors.Is(err, io.EOF) {
		return 0, ErrTimeout
	}
	return n, err
}

func (f *darwinSerialFile) SetReadTimeout(d time.Duration) error {
	ms := uint(d.Milliseconds())
	if ms < 100 {
		ms = 100
	}
	next := f.opts
	next.MinimumReadSize = 0
	next.InterCharacterTimeout = ms
	return f.applyOptions(next)
}

func (f *darwinSerialFile) SetDTR(asserted bool) error {
	req := uintptr(unix.TIOCMBIC)
	if asserted {
		req = uintptr(unix.TIOCMBIS)
	}
	bit := int32(unix.TIOCM_DTR)
	_, _, errno := syscall.Syscall(syscall.SYS_IOCTL, f.File.Fd(), req, uintptr(unsafe.Pointer(&bit)))
	if errno != 0 {
		return os.NewSyscallError("SYS_IOCTL (DTR)", errno)
	}
	return nil
}

func (f *darwinSerialFile) SetRTS(asserted bool) error {
	req := uintptr(unix.TIOCMBIC)
	if asserted {
		req = uintptr(unix.TIOCMBIS)
	}
	bit := int32(unix.TIOCM_RTS)
	_, _, errno := syscall.Syscall(syscall.SYS_IOCTL, f.File.Fd(), req, uintptr(unsafe.Pointer(&bit)))
	if errno != 0 {
		return os.NewSyscallError("SYS_IOCTL (RTS)", errno)
	}
	return nil
}

func (f *darwinSerialFile) SetBreak(on bool) error {
	req := uintptr(unix.TIOCCBRK)
	if on {
		req = uintptr(unix.TIOCSBRK)
	}
	_, _, errno := syscall.Syscall(syscall.SYS_IOCTL, f.File.Fd(), req, 0)
	if errno != 0 {
		return os.NewSyscallError("SYS_IOCTL (BREAK)", errno)
	}
	return nil
}

func (f *darwinSerialFile) SetBaudRate(baud uint) error {
	next := f.opts
	next.BaudRate = baud
	return f.applyOptions(next)
}

func (f *darwinSerialFile) Flush() error {
	what := int32(0) // 0 flushes both FREAD and FWRITE on Darwin/BSD
	_, _, errno := syscall.Syscall(syscall.SYS_IOCTL, f.File.Fd(), uintptr(unix.TIOCFLUSH), uintptr(unsafe.Pointer(&what)))
	if errno != 0 {
		return os.NewSyscallError("SYS_IOCTL (TIOCFLUSH)", errno)
	}
	return nil
}

func (f *darwinSerialFile) Close() error {
	if f.clearExcl {
		_, _, _ = syscall.Syscall(syscall.SYS_IOCTL, f.File.Fd(), uintptr(syscall.TIOCNXCL), 0)
	}
	return f.File.Close()
}

func openInternal(options OpenOptions) (Port, error) {
	file, err := os.OpenFile(
		options.PortName,
		syscall.O_RDWR|syscall.O_NOCTTY|syscall.O_NONBLOCK,
		0600,
	)
	if err != nil {
		return nil, err
	}

	if !options.NonExclusive {
		if _, _, errno := syscall.Syscall(syscall.SYS_IOCTL, file.Fd(), uintptr(syscall.TIOCEXCL), 0); errno != 0 {
			file.Close()
			return nil, os.NewSyscallError("SYS_IOCTL (TIOCEXCL)", errno)
		}
	}

	r1, _, errno := syscall.Syscall(syscall.SYS_FCNTL, file.Fd(), uintptr(syscall.F_SETFL), 0)
	if errno != 0 {
		file.Close()
		return nil, os.NewSyscallError("SYS_FCNTL", errno)
	}
	if r1 != 0 {
		file.Close()
		return nil, errors.New("unknown error from SYS_FCNTL")
	}

	sf := &darwinSerialFile{
		File:      file,
		opts:      options,
		clearExcl: !options.NonExclusive,
	}
	if err := sf.applyOptions(options); err != nil {
		file.Close()
		return nil, err
	}
	return sf, nil
}
