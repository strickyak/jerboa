GOWORK ?= off
GOENV  := GOWORK=$(GOWORK) CGO_ENABLED=0
AVR_CC := clang
AVR_CFLAGS := --target=avr -mmcu=attiny1616 -Os -Wall -Wextra -ffreestanding -nostdlib -fno-builtin

AVRLINK := .build/avrlink

ROOT_HEX := \
	vfo1.hex \
	smiley.hex \
	scope.hex \
	fft.hex \
	dual.hex \
	quad.hex \
	quint.hex \
	display.hex \
	mod2.hex \
	mod3.hex \
	robots_t.hex \
	tritone_player.hex

SINGLE_HEX := \
	single/idle.hex \
	single/lfo_sine.hex \
	single/lfo_tri.hex \
	single/vfo_sine.hex \
	single/vfo_tri.hex \
	single/echo.hex \
	single/random_noise.hex \
	single/vcf.hex \
	single/vca_2q.hex \
	single/vca_4q.hex \
	single/envelope.hex \
	single/sample_hold.hex \
	single/slew.hex \
	single/jesu.hex \
	single/quant_chromatic.hex \
	single/quant_major.hex \
	single/quant_maj_penta.hex \
	single/quant_min_penta.hex \
	single/quant_min_12356.hex \
	single/arp_major.hex \
	single/arp_minor.hex \
	single/tritone_ch0.hex \
	single/tritone_ch1.hex \
	single/tritone_ch2.hex \
	single/robots_t.hex

THIRD_HEX := \
	third/vco.hex \
	third/vcf.hex \
	third/amp.hex \
	third/misc.hex \
	third/quantizer.hex \
	third/arpeggio.hex \
	third/tune.hex \
	third/harmonics.hex \
	third/fm.hex \
	third/triangle.hex \
	third/combo.hex \
	third/poisson.hex

ALL_HEX := $(ROOT_HEX) $(SINGLE_HEX) $(THIRD_HEX)

.PHONY: all hex single third build pubweb-bin fritz-bin pcb-render test cross clean scan leds ports serve serve-pubweb vfo1 smiley scope fft dual quad quint display mod2 mod3 robots_t tritone_player

all: hex build pubweb-bin fritz-bin

hex: $(ALL_HEX)

single: $(SINGLE_HEX)

third: $(THIRD_HEX)

$(AVRLINK): cmd/avrlink/main.go internal/avrlink/avrlink.go
	@mkdir -p .build
	$(GOENV) go build -o $(AVRLINK) ./cmd/avrlink

build: $(ALL_HEX)
	$(GOENV) go build -o jerboa ./cmd/jerboa

pubweb-bin:
	$(GOENV) go build -o pubweb ./cmd/pubweb

fritz-bin:
	$(GOENV) go build -o fritz ./cmd/fritz

pcb-render:
	kicad-cli pcb render --side top --background transparent --quality high -w 1200 -h 1500 -o internal/fritz/pcb_top.png kicad/tiny1616four.kicad_pcb

vfo1: vfo1.hex
smiley: smiley.hex
scope: scope.hex
fft: fft.hex
dual: dual.hex
quad: quad.hex
quint: quint.hex
display: display.hex
mod2: mod2.hex
mod3: mod3.hex
robots_t: robots_t.hex
tritone_player: tritone_player.hex

# ---------------------------------------------------------------------------
# Multi-mode & Display Root Firmware (*.hex)
# ---------------------------------------------------------------------------

mod-vfo1/generated_vfo1_tables.h: cmd/make-vfo1-tables/main.go
	$(GOENV) go run ./cmd/make-vfo1-tables > $@

mod-vfo1/vfo1.o: mod-vfo1/vfo1.c firmware/jerboa1616.h mod-vfo1/generated_vfo1_tables.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-vfo1/vfo1.c -o $@

vfo1.hex: mod-vfo1/vfo1.o $(AVRLINK)
	$(AVRLINK) -in mod-vfo1/vfo1.o -out vfo1.hex -bin mod-vfo1/vfo1.bin

mod-disp-smiley/smiley.o: mod-disp-smiley/smiley.c firmware/jerboa1616.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-disp-smiley/smiley.c -o $@

smiley.hex: mod-disp-smiley/smiley.o $(AVRLINK)
	$(AVRLINK) -in mod-disp-smiley/smiley.o -out smiley.hex -bin mod-disp-smiley/smiley.bin

mod-disp-scope/scope.o: mod-disp-scope/scope.c firmware/jerboa1616.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-disp-scope/scope.c -o $@

scope.hex: mod-disp-scope/scope.o $(AVRLINK)
	$(AVRLINK) -in mod-disp-scope/scope.o -out scope.hex -bin mod-disp-scope/scope.bin

mod-disp-fft/generated_fft_tables.h: cmd/make-fft-tables/main.go
	$(GOENV) go run ./cmd/make-fft-tables > $@

mod-disp-fft/fft.o: mod-disp-fft/fft.c firmware/jerboa1616.h mod-disp-fft/generated_fft_tables.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-disp-fft/fft.c -o $@

fft.hex: mod-disp-fft/fft.o $(AVRLINK)
	$(AVRLINK) -in mod-disp-fft/fft.o -out fft.hex -bin mod-disp-fft/fft.bin

mod-disp-dual/dual.o: mod-disp-dual/dual.c firmware/jerboa1616.h mod-disp-fft/generated_fft_tables.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-disp-dual/dual.c -o $@

dual.hex: mod-disp-dual/dual.o $(AVRLINK)
	$(AVRLINK) -in mod-disp-dual/dual.o -out dual.hex -bin mod-disp-dual/dual.bin

mod-disp-quad/quad.o: mod-disp-quad/quad.c firmware/jerboa1616.h mod-disp-fft/generated_fft_tables.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-disp-quad/quad.c -o $@

quad.hex: mod-disp-quad/quad.o $(AVRLINK)
	$(AVRLINK) -in mod-disp-quad/quad.o -out quad.hex -bin mod-disp-quad/quad.bin

mod-disp-quint/quint.o: mod-disp-quint/quint.c firmware/jerboa1616.h mod-disp-fft/generated_fft_tables.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-disp-quint/quint.c -o $@

quint.hex: mod-disp-quint/quint.o $(AVRLINK)
	$(AVRLINK) -in mod-disp-quint/quint.o -out quint.hex -bin mod-disp-quint/quint.bin

mod-disp-display/display.o: mod-disp-display/display.c firmware/jerboa1616.h mod-disp-fft/generated_fft_tables.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-disp-display/display.c -o $@

display.hex: mod-disp-display/display.o $(AVRLINK)
	$(AVRLINK) -in mod-disp-display/display.o -out display.hex -bin mod-disp-display/display.bin

mod-mod2/generated_jesu_table.h: cmd/make-jesu-table/main.go
	$(GOENV) go run ./cmd/make-jesu-table > $@

mod-mod2/mod2.o: mod-mod2/mod2.c firmware/jerboa1616.h mod-mod2/generated_jesu_table.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-mod2/mod2.c -o $@

mod2.hex: mod-mod2/mod2.o $(AVRLINK)
	$(AVRLINK) -in mod-mod2/mod2.o -out mod2.hex -bin mod-mod2/mod2.bin

mod-mod3/generated_mod3_tables.h: cmd/make-mod3-tables/main.go
	$(GOENV) go run ./cmd/make-mod3-tables > $@

mod-mod3/mod3.o: mod-mod3/mod3.c firmware/jerboa1616.h mod-mod3/generated_mod3_tables.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-mod3/mod3.c -o $@

mod3.hex: mod-mod3/mod3.o $(AVRLINK)
	$(AVRLINK) -in mod-mod3/mod3.o -out mod3.hex -bin mod-mod3/mod3.bin

mod-robots-t/generated_robots_table.h: cmd/make-robots-table/main.go
	$(GOENV) go run ./cmd/make-robots-table > $@

mod-robots-t/robots_t.o: mod-robots-t/robots_t.c firmware/jerboa1616.h mod-robots-t/generated_robots_table.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-robots-t/robots_t.c -o $@

robots_t.hex: mod-robots-t/robots_t.o $(AVRLINK)
	$(AVRLINK) -in mod-robots-t/robots_t.o -out robots_t.hex -bin mod-robots-t/robots_t.bin

mod-tritone-player/tritone_player.o: mod-tritone-player/tritone_player.c firmware/jerboa1616.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-tritone-player/tritone_player.c -o $@

tritone_player.hex: mod-tritone-player/tritone_player.o $(AVRLINK)
	$(AVRLINK) -in mod-tritone-player/tritone_player.o -out tritone_player.hex -bin mod-tritone-player/tritone_player.bin

# ---------------------------------------------------------------------------
# Single-Purpose Firmware Variants (single/*.hex — Green status LED @ 10% PWM)
# ---------------------------------------------------------------------------

define build_single_hex
	@mkdir -p single .build/single
	$(AVR_CC) $(AVR_CFLAGS) $(2) -c $(1) -o .build/single/$(basename $(notdir $@)).o
	$(AVRLINK) -in .build/single/$(basename $(notdir $@)).o -out $@ -bin .build/single/$(basename $(notdir $@)).bin
endef

single/idle.hex: mod-idle/idle.c firmware/jerboa1616.h $(AVRLINK)
	$(call build_single_hex,mod-idle/idle.c,)

single/lfo_sine.hex: mod-vfo1/vfo1.c firmware/jerboa1616.h mod-vfo1/generated_vfo1_tables.h $(AVRLINK)
	$(call build_single_hex,mod-vfo1/vfo1.c,-DFIXED_MODE=0)

single/lfo_tri.hex: mod-vfo1/vfo1.c firmware/jerboa1616.h mod-vfo1/generated_vfo1_tables.h $(AVRLINK)
	$(call build_single_hex,mod-vfo1/vfo1.c,-DFIXED_MODE=1)

single/vfo_sine.hex: mod-vfo1/vfo1.c firmware/jerboa1616.h mod-vfo1/generated_vfo1_tables.h $(AVRLINK)
	$(call build_single_hex,mod-vfo1/vfo1.c,-DFIXED_MODE=2)

single/vfo_tri.hex: mod-vfo1/vfo1.c firmware/jerboa1616.h mod-vfo1/generated_vfo1_tables.h $(AVRLINK)
	$(call build_single_hex,mod-vfo1/vfo1.c,-DFIXED_MODE=3)

single/echo.hex: mod-mod2/mod2.c firmware/jerboa1616.h mod-mod2/generated_jesu_table.h $(AVRLINK)
	$(call build_single_hex,mod-mod2/mod2.c,-DFIXED_MODE=0)

single/random_noise.hex: mod-mod2/mod2.c firmware/jerboa1616.h mod-mod2/generated_jesu_table.h $(AVRLINK)
	$(call build_single_hex,mod-mod2/mod2.c,-DFIXED_MODE=1)

single/vcf.hex: mod-mod2/mod2.c firmware/jerboa1616.h mod-mod2/generated_jesu_table.h $(AVRLINK)
	$(call build_single_hex,mod-mod2/mod2.c,-DFIXED_MODE=2)

single/vca_4q.hex: mod-mod2/mod2.c firmware/jerboa1616.h mod-mod2/generated_jesu_table.h $(AVRLINK)
	$(call build_single_hex,mod-mod2/mod2.c,-DFIXED_MODE=3)

single/envelope.hex: mod-mod2/mod2.c firmware/jerboa1616.h mod-mod2/generated_jesu_table.h $(AVRLINK)
	$(call build_single_hex,mod-mod2/mod2.c,-DFIXED_MODE=4)

single/sample_hold.hex: mod-mod2/mod2.c firmware/jerboa1616.h mod-mod2/generated_jesu_table.h $(AVRLINK)
	$(call build_single_hex,mod-mod2/mod2.c,-DFIXED_MODE=5)

single/slew.hex: mod-mod2/mod2.c firmware/jerboa1616.h mod-mod2/generated_jesu_table.h $(AVRLINK)
	$(call build_single_hex,mod-mod2/mod2.c,-DFIXED_MODE=6)

single/jesu.hex: mod-mod2/mod2.c firmware/jerboa1616.h mod-mod2/generated_jesu_table.h $(AVRLINK)
	$(call build_single_hex,mod-mod2/mod2.c,-DFIXED_MODE=7)

single/vca_2q.hex: mod-mod2/mod2.c firmware/jerboa1616.h mod-mod2/generated_jesu_table.h $(AVRLINK)
	$(call build_single_hex,mod-mod2/mod2.c,-DFIXED_MODE=8)

single/quant_chromatic.hex: mod-mod3/mod3.c firmware/jerboa1616.h mod-mod3/generated_mod3_tables.h $(AVRLINK)
	$(call build_single_hex,mod-mod3/mod3.c,-DFIXED_MODE=1)

single/quant_major.hex: mod-mod3/mod3.c firmware/jerboa1616.h mod-mod3/generated_mod3_tables.h $(AVRLINK)
	$(call build_single_hex,mod-mod3/mod3.c,-DFIXED_MODE=2)

single/quant_maj_penta.hex: mod-mod3/mod3.c firmware/jerboa1616.h mod-mod3/generated_mod3_tables.h $(AVRLINK)
	$(call build_single_hex,mod-mod3/mod3.c,-DFIXED_MODE=3)

single/quant_min_penta.hex: mod-mod3/mod3.c firmware/jerboa1616.h mod-mod3/generated_mod3_tables.h $(AVRLINK)
	$(call build_single_hex,mod-mod3/mod3.c,-DFIXED_MODE=4)

single/quant_min_12356.hex: mod-mod3/mod3.c firmware/jerboa1616.h mod-mod3/generated_mod3_tables.h $(AVRLINK)
	$(call build_single_hex,mod-mod3/mod3.c,-DFIXED_MODE=5)

single/arp_major.hex: mod-mod3/mod3.c firmware/jerboa1616.h mod-mod3/generated_mod3_tables.h $(AVRLINK)
	$(call build_single_hex,mod-mod3/mod3.c,-DFIXED_MODE=6)

single/arp_minor.hex: mod-mod3/mod3.c firmware/jerboa1616.h mod-mod3/generated_mod3_tables.h $(AVRLINK)
	$(call build_single_hex,mod-mod3/mod3.c,-DFIXED_MODE=7)

single/tritone_ch0.hex: mod-tritone-player/tritone_player.c firmware/jerboa1616.h $(AVRLINK)
	$(call build_single_hex,mod-tritone-player/tritone_player.c,-DFIXED_VOICE=0)

single/tritone_ch1.hex: mod-tritone-player/tritone_player.c firmware/jerboa1616.h $(AVRLINK)
	$(call build_single_hex,mod-tritone-player/tritone_player.c,-DFIXED_VOICE=1)

single/tritone_ch2.hex: mod-tritone-player/tritone_player.c firmware/jerboa1616.h $(AVRLINK)
	$(call build_single_hex,mod-tritone-player/tritone_player.c,-DFIXED_VOICE=2)

single/robots_t.hex: mod-robots-t/robots_t.c firmware/jerboa1616.h mod-robots-t/generated_robots_table.h $(AVRLINK)
	$(call build_single_hex,mod-robots-t/robots_t.c,-DSINGLE_GREEN_LED=1)

# ---------------------------------------------------------------------------
# Third-Generation Modules (third/*.hex — Octal RYG @ 10% PWM + 0x3800 UPDI Mailbox)
# ---------------------------------------------------------------------------

define build_third_hex
	@mkdir -p third .build/third
	$(AVR_CC) $(AVR_CFLAGS) $(2) -c $(1) -o .build/third/$(basename $(notdir $@)).o
	$(AVRLINK) -in .build/third/$(basename $(notdir $@)).o -out $@ -bin .build/third/$(basename $(notdir $@)).bin
endef

third/vco.hex: mod-third-vco/vco.c firmware/jerboa1616.h firmware/jerboa_third.h mod-vfo1/generated_vfo1_tables.h $(AVRLINK)
	$(call build_third_hex,mod-third-vco/vco.c,)

mod-third-vcf/generated_vcf_tables.h: cmd/make-vcf-tables/main.go
	@mkdir -p mod-third-vcf
	$(GOENV) go run ./cmd/make-vcf-tables > $@

third/vcf.hex: mod-third-vcf/vcf.c firmware/jerboa1616.h firmware/jerboa_third.h mod-third-vcf/generated_vcf_tables.h $(AVRLINK)
	$(call build_third_hex,mod-third-vcf/vcf.c,)

third/amp.hex: mod-third-amp/amp.c firmware/jerboa1616.h firmware/jerboa_third.h $(AVRLINK)
	$(call build_third_hex,mod-third-amp/amp.c,)

third/misc.hex: mod-third-misc/misc.c firmware/jerboa1616.h firmware/jerboa_third.h mod-vfo1/generated_vfo1_tables.h $(AVRLINK)
	$(call build_third_hex,mod-third-misc/misc.c,)

third/quantizer.hex: mod-third-quantizer/quantizer.c firmware/jerboa1616.h firmware/jerboa_third.h mod-mod3/generated_mod3_tables.h $(AVRLINK)
	$(call build_third_hex,mod-third-quantizer/quantizer.c,)

third/arpeggio.hex: mod-third-arpeggio/arpeggio.c firmware/jerboa1616.h firmware/jerboa_third.h mod-mod3/generated_mod3_tables.h $(AVRLINK)
	$(call build_third_hex,mod-third-arpeggio/arpeggio.c,)

mod-third-tune/generated_tune_tables.h: cmd/make-tune-tables/main.go
	@mkdir -p mod-third-tune
	$(GOENV) go run ./cmd/make-tune-tables > $@

third/tune.hex: mod-third-tune/tune.c firmware/jerboa1616.h firmware/jerboa_third.h mod-third-tune/generated_tune_tables.h $(AVRLINK)
	$(call build_third_hex,mod-third-tune/tune.c,)

mod-third-harmonics/generated_harmonics_tables.h: cmd/make-harmonics-tables/main.go
	@mkdir -p mod-third-harmonics
	$(GOENV) go run ./cmd/make-harmonics-tables > $@

third/harmonics.hex: mod-third-harmonics/harmonics.c firmware/jerboa1616.h firmware/jerboa_third.h mod-third-harmonics/generated_harmonics_tables.h $(AVRLINK)
	$(call build_third_hex,mod-third-harmonics/harmonics.c,)

mod-third-fm/generated_fm_tables.h: cmd/make-fm-tables/main.go
	@mkdir -p mod-third-fm
	$(GOENV) go run ./cmd/make-fm-tables > $@

third/fm.hex: mod-third-fm/fm.c firmware/jerboa1616.h firmware/jerboa_third.h mod-third-fm/generated_fm_tables.h $(AVRLINK)
	$(call build_third_hex,mod-third-fm/fm.c,)

mod-third-triangle/generated_triangle_tables.h: cmd/make-triangle-tables/main.go
	@mkdir -p mod-third-triangle
	$(GOENV) go run ./cmd/make-triangle-tables > $@

third/triangle.hex: mod-third-triangle/triangle.c firmware/jerboa1616.h firmware/jerboa_third.h mod-third-triangle/generated_triangle_tables.h $(AVRLINK)
	$(call build_third_hex,mod-third-triangle/triangle.c,)

third/combo.hex: mod-third-combo/combo.c firmware/jerboa1616.h firmware/jerboa_third.h mod-vfo1/generated_vfo1_tables.h mod-third-vcf/generated_vcf_tables.h $(AVRLINK)
	$(call build_third_hex,mod-third-combo/combo.c,)

mod-third-poisson/generated_poisson_tables.h: cmd/make-poisson-tables/main.go
	@mkdir -p mod-third-poisson
	$(GOENV) go run ./cmd/make-poisson-tables > $@

third/poisson.hex: mod-third-poisson/poisson.c firmware/jerboa1616.h firmware/jerboa_third.h mod-vfo1/generated_vfo1_tables.h mod-third-poisson/generated_poisson_tables.h $(AVRLINK)
	$(call build_third_hex,mod-third-poisson/poisson.c,)

# ---------------------------------------------------------------------------
# Tests, Cross-Compilation & Hardware Helpers
# ---------------------------------------------------------------------------

test: hex
	$(GOENV) go test -v ./...

cross: hex
	mkdir -p dist
	$(GOENV) GOOS=linux   GOARCH=amd64 go build -o dist/jerboa-linux-amd64       ./cmd/jerboa
	$(GOENV) GOOS=linux   GOARCH=arm64 go build -o dist/jerboa-linux-arm64       ./cmd/jerboa
	$(GOENV) GOOS=linux   GOARCH=arm   go build -o dist/jerboa-linux-arm         ./cmd/jerboa
	$(GOENV) GOOS=darwin  GOARCH=arm64 go build -o dist/jerboa-darwin-arm64      ./cmd/jerboa
	$(GOENV) GOOS=darwin  GOARCH=amd64 go build -o dist/jerboa-darwin-amd64      ./cmd/jerboa
	$(GOENV) GOOS=windows GOARCH=amd64 go build -o dist/jerboa-windows-amd64.exe ./cmd/jerboa
	$(GOENV) GOOS=windows GOARCH=arm64 go build -o dist/jerboa-windows-arm64.exe ./cmd/jerboa

ports: build
	./jerboa ports

scan: build
	./jerboa scan

leds: build
	./jerboa leds

serve: build
	./jerboa --listen=':8080'

serve-pubweb: hex pubweb-bin
	./pubweb --hex-dir=. --listen=':8080'

clean:
	rm -rf jerboa pubweb fritz dist .build $(ROOT_HEX) $(SINGLE_HEX) $(THIRD_HEX) mod-vfo1/*.o mod-vfo1/*.bin mod-disp-smiley/*.o mod-disp-smiley/*.bin mod-disp-scope/*.o mod-disp-scope/*.bin mod-disp-fft/*.o mod-disp-fft/*.bin mod-disp-dual/*.o mod-disp-dual/*.bin mod-disp-quad/*.o mod-disp-quad/*.bin mod-disp-quint/*.o mod-disp-quint/*.bin mod-disp-display/*.o mod-disp-display/*.bin mod-mod2/*.o mod-mod2/*.bin mod-mod3/*.o mod-mod3/*.bin mod-robots-t/*.o mod-robots-t/*.bin mod-tritone-player/*.o mod-tritone-player/*.bin mod-idle/*.o mod-idle/*.bin mod-third-*/*.o mod-third-*/*.bin
