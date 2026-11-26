# nfcd-nxp-i2c-plugin: NCI over I2C for NXP NFC controllers, as an nfcd plugin
NAME = nxp_i2c
LIB = $(NAME).so
PKGS = libncicore libnciplugin libglibutil gobject-2.0 glib-2.0 nfcd-plugin
CFLAGS ?= -O2 -g
FULL_CFLAGS = $(CFLAGS) -fPIC -Wall -DNFC_PLUGIN_EXTERNAL -Isrc/uapi $(shell pkg-config --cflags $(PKGS))
LIBS = $(shell pkg-config --libs libncicore libnciplugin libglibutil gobject-2.0 glib-2.0)
PLUGIN_DIR ?= /usr/lib64/nfcd/plugins

all: $(LIB)
$(LIB): src/nxp_i2c_plugin.c
	$(CC) $(FULL_CFLAGS) -shared -o $@ $< $(LDFLAGS) $(LIBS)
install: $(LIB)
	install -D -m 755 $(LIB) $(DESTDIR)$(PLUGIN_DIR)/$(LIB)
	install -D -m 644 config/nxp-i2c.conf $(DESTDIR)/etc/nfcd/nxp-i2c.conf
	install -D -m 644 config/nxp-i2c-init.hex $(DESTDIR)/etc/nfcd/nxp-i2c-init.hex
clean:
	rm -f $(LIB)
