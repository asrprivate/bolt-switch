CC       := clang
CFLAGS   := -O2 -Wall -Wextra
FRAMEWORKS := -framework IOKit -framework CoreFoundation -framework CoreGraphics
PREFIX   ?= $(HOME)/.local
BINDIR   := $(PREFIX)/bin
TARGET   := bolt-switch

.PHONY: all universal install uninstall clean

all: $(TARGET)

$(TARGET): bolt-switch.c
	$(CC) $(CFLAGS) $(FRAMEWORKS) $< -o $@

universal: bolt-switch.c
	$(CC) $(CFLAGS) -arch arm64 -arch x86_64 $(FRAMEWORKS) $< -o $(TARGET)

install: $(TARGET)
	mkdir -p $(BINDIR)
	install -m 755 $(TARGET) $(BINDIR)/$(TARGET)
	@echo "Installed to $(BINDIR)/$(TARGET)"

uninstall:
	rm -f $(BINDIR)/$(TARGET)

clean:
	rm -f $(TARGET)
