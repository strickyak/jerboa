// Adapted from github.com/jacobsa/go-serial and strickyak's tether serial.go.
// See serial.LICENSE (Apache License 2.0).

// Copyright 2011 Aaron Jacobs. All Rights Reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Package serial provides cross-platform serial port I/O and modem-line
// control (DTR, RTS, BREAK, in-place baud switching) for Linux (x86/ARM),
// macOS (Intel/Apple Silicon), and Windows.
package serial

import (
	"errors"
	"io"
	"math"
	"syscall"
	"time"
)

// ParityMode represents UART parity configuration.
type ParityMode int

const (
	PARITY_NONE ParityMode = 0
	PARITY_ODD  ParityMode = 1
	PARITY_EVEN ParityMode = 2
)

// StandardBaudRates lists standard POSIX termios baud rates.
var StandardBaudRates = map[uint]bool{
	50:     true,
	75:     true,
	110:    true,
	134:    true,
	150:    true,
	200:    true,
	300:    true,
	600:    true,
	1200:   true,
	1800:   true,
	2400:   true,
	4800:   true,
	7200:   true,
	9600:   true,
	14400:  true,
	19200:  true,
	28800:  true,
	38400:  true,
	57600:  true,
	76800:  true,
	115200: true,
	230400: true,
}

// IsStandardBaudRate reports whether baudRate is a standard POSIX speed.
func IsStandardBaudRate(baudRate uint) bool { return StandardBaudRates[baudRate] }

// ErrTimeout is returned when a serial read exceeds its configured timeout.
var ErrTimeout = errors.New("serial: read timeout")

// Port extends io.ReadWriteCloser with modem control lines (DTR/RTS),
// break generation, buffer flushing, and in-place baud rate updates.
type Port interface {
	io.ReadWriteCloser

	// SetDTR asserts or de-asserts the UART DTR control line.
	// Note: Hardware pins such as CH340K /DTR are active-low:
	//   asserted == true  -> /DTR pin is driven LOW  (0 V, logic 0)
	//   asserted == false -> /DTR pin is driven HIGH (+5 V, logic 1)
	SetDTR(asserted bool) error

	// SetRTS asserts or de-asserts the UART RTS control line.
	// Note: Hardware pins such as CH340K /RTS are active-low:
	//   asserted == true  -> /RTS pin is driven LOW  (0 V, logic 0)
	//   asserted == false -> /RTS pin is driven HIGH (+5 V, logic 1)
	SetRTS(asserted bool) error

	// SetBreak asserts (TX held LOW) or clears a UART break condition.
	SetBreak(on bool) error

	// SetBaudRate changes the port's baud rate in-place without reopening
	// the port or disturbing DTR/RTS modem control lines.
	SetBaudRate(baud uint) error

	// Flush discards unread RX bytes and unsent TX bytes in OS buffers.
	Flush() error

	// SetReadTimeout updates the maximum wait time for Read calls.
	SetReadTimeout(d time.Duration) error
}

// OpenOptions contains the parameters for opening a serial port.
type OpenOptions struct {
	PortName              string
	BaudRate              uint
	DataBits              uint
	StopBits              uint
	ParityMode            ParityMode
	RTSCTSFlowControl     bool
	InterCharacterTimeout uint // milliseconds (recommend >= 100 when MinimumReadSize == 0)
	MinimumReadSize       uint

	Rs485Enable             bool
	Rs485RtsHighDuringSend  bool
	Rs485RtsHighAfterSend   bool
	Rs485RxDuringTx         bool
	Rs485DelayRtsBeforeSend int
	Rs485DelayRtsAfterSend  int

	// Do not acquire exclusive access (TIOCEXCL) on the serial port.
	NonExclusive bool
}

// IsBusy reports whether err indicates the serial device is already locked/busy.
func IsBusy(err error) bool {
	return err != nil && errors.Is(err, syscall.EBUSY)
}

// Open opens and configures a serial Port using OS-specific primitives.
func Open(options OpenOptions) (Port, error) {
	return openInternal(options)
}

func round(f float64) float64 {
	return math.Floor(f + 0.5)
}
