GOWORK ?= off
GOENV  := GOWORK=$(GOWORK) CGO_ENABLED=0
AVR_CC := clang
AVR_CFLAGS := --target=avr -mmcu=attiny1616 -Os -Wall -Wextra -ffreestanding -nostdlib -fno-builtin

.PHONY: all build test cross clean scan leds ports vfo1 smiley scope mod2 mod3 robots_t tritone_player

all: build vfo1.hex smiley.hex scope.hex mod2.hex mod3.hex robots_t.hex tritone_player.hex

build:
	$(GOENV) go build -o jerboa ./cmd/jerboa

vfo1: vfo1.hex
smiley: smiley.hex
scope: scope.hex
mod2: mod2.hex
mod3: mod3.hex
robots_t: robots_t.hex
tritone_player: tritone_player.hex

mod-vfo1/generated_vfo1_tables.h: cmd/make-vfo1-tables/main.go
	$(GOENV) go run ./cmd/make-vfo1-tables > $@

mod-vfo1/vfo1.o: mod-vfo1/vfo1.c firmware/jerboa1616.h mod-vfo1/generated_vfo1_tables.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-vfo1/vfo1.c -o $@

vfo1.hex: mod-vfo1/vfo1.o cmd/avrlink/main.go internal/avrlink/avrlink.go
	$(GOENV) go run ./cmd/avrlink -in mod-vfo1/vfo1.o -out vfo1.hex -bin mod-vfo1/vfo1.bin

mod-disp-smiley/smiley.o: mod-disp-smiley/smiley.c firmware/jerboa1616.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-disp-smiley/smiley.c -o $@

smiley.hex: mod-disp-smiley/smiley.o cmd/avrlink/main.go internal/avrlink/avrlink.go
	$(GOENV) go run ./cmd/avrlink -in mod-disp-smiley/smiley.o -out smiley.hex -bin mod-disp-smiley/smiley.bin

mod-disp-scope/scope.o: mod-disp-scope/scope.c firmware/jerboa1616.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-disp-scope/scope.c -o $@

scope.hex: mod-disp-scope/scope.o cmd/avrlink/main.go internal/avrlink/avrlink.go
	$(GOENV) go run ./cmd/avrlink -in mod-disp-scope/scope.o -out scope.hex -bin mod-disp-scope/scope.bin

mod-mod2/generated_jesu_table.h: cmd/make-jesu-table/main.go
	$(GOENV) go run ./cmd/make-jesu-table > $@

mod-mod2/mod2.o: mod-mod2/mod2.c firmware/jerboa1616.h mod-mod2/generated_jesu_table.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-mod2/mod2.c -o $@

mod2.hex: mod-mod2/mod2.o cmd/avrlink/main.go internal/avrlink/avrlink.go
	$(GOENV) go run ./cmd/avrlink -in mod-mod2/mod2.o -out mod2.hex -bin mod-mod2/mod2.bin

mod-mod3/generated_mod3_tables.h: cmd/make-mod3-tables/main.go
	$(GOENV) go run ./cmd/make-mod3-tables > $@

mod-mod3/mod3.o: mod-mod3/mod3.c firmware/jerboa1616.h mod-mod3/generated_mod3_tables.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-mod3/mod3.c -o $@

mod3.hex: mod-mod3/mod3.o cmd/avrlink/main.go internal/avrlink/avrlink.go
	$(GOENV) go run ./cmd/avrlink -in mod-mod3/mod3.o -out mod3.hex -bin mod-mod3/mod3.bin

mod-robots-t/generated_robots_table.h: cmd/make-robots-table/main.go
	$(GOENV) go run ./cmd/make-robots-table > $@

mod-robots-t/robots_t.o: mod-robots-t/robots_t.c firmware/jerboa1616.h mod-robots-t/generated_robots_table.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-robots-t/robots_t.c -o $@

robots_t.hex: mod-robots-t/robots_t.o cmd/avrlink/main.go internal/avrlink/avrlink.go
	$(GOENV) go run ./cmd/avrlink -in mod-robots-t/robots_t.o -out robots_t.hex -bin mod-robots-t/robots_t.bin

mod-tritone-player/tritone_player.o: mod-tritone-player/tritone_player.c firmware/jerboa1616.h
	$(AVR_CC) $(AVR_CFLAGS) -c mod-tritone-player/tritone_player.c -o $@

tritone_player.hex: mod-tritone-player/tritone_player.o cmd/avrlink/main.go internal/avrlink/avrlink.go
	$(GOENV) go run ./cmd/avrlink -in mod-tritone-player/tritone_player.o -out tritone_player.hex -bin mod-tritone-player/tritone_player.bin

test:
	$(GOENV) go test -v ./...

cross:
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

clean:
	rm -rf jerboa dist vfo1.hex smiley.hex scope.hex mod2.hex mod3.hex robots_t.hex tritone_player.hex mod-vfo1/*.o mod-vfo1/*.bin mod-disp-smiley/*.o mod-disp-smiley/*.bin mod-disp-scope/*.o mod-disp-scope/*.bin mod-mod2/*.o mod-mod2/*.bin mod-mod3/*.o mod-mod3/*.bin mod-robots-t/*.o mod-robots-t/*.bin mod-tritone-player/*.o mod-tritone-player/*.bin
