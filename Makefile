CC      ?= cc
CFLAGS  := -std=c11 -O2 -Wall -Wextra -Wpedantic -Werror
BIN     := m1807ha-thermal-guard
UNIT    := m1807ha-thermal-guard.service

.PHONY: all clean install uninstall

all: $(BIN)

$(BIN): $(BIN).c
	$(CC) $(CFLAGS) -o $@ $<

install: $(BIN)
	install -Dm755 $(BIN) /usr/local/bin/$(BIN)
	install -Dm644 $(UNIT) /etc/systemd/system/$(UNIT)

uninstall:
	rm -f /usr/local/bin/$(BIN) /etc/systemd/system/$(UNIT)

clean:
	rm -f $(BIN)
