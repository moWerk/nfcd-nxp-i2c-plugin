Name:       nfcd-nxp-i2c-plugin
Summary:    NCI over I2C for NXP NFC controllers, nfcd plugin for native ports
Version:    0.1
Release:    5
License:    BSD
URL:        https://github.com/moWerk
Source0:    %{name}-%{version}.tar.gz
BuildRequires: pkgconfig(libncicore)
BuildRequires: pkgconfig(libnciplugin)
BuildRequires: pkgconfig(libglibutil)
BuildRequires: pkgconfig(nfcd-plugin)
Requires:   nfcd
Requires:   libncicore
Requires:   libnciplugin

%description
nfcd talks NCI itself (libncicore); this plugin moves the frames to an NXP
controller (PN553/PN557 class) through i2c-dev and the GPIO character device,
for mainline kernels without the Android NFC HAL. No kernel NFC driver may be
bound to the controller.

%prep
%setup -q -n %{name}-%{version}

%build
make %{?_smp_mflags} CFLAGS="%{optflags}"

%install
make install DESTDIR=%{buildroot} PLUGIN_DIR=%{_libdir}/nfcd/plugins

%post
systemctl reload-or-try-restart nfcd.service ||:

%postun
systemctl reload-or-try-restart nfcd.service ||:

%files
%{_libdir}/nfcd/plugins/nxp_i2c.so
%config(noreplace) %{_sysconfdir}/nfcd/nxp-i2c.conf
%config(noreplace) %{_sysconfdir}/nfcd/nxp-i2c-init.hex
