Name: open3dscan-setup
Version: 0.11.0
Release: 1
Summary: Device-specific Polkit helper for Open3DScan
License: Apache-2.0 OR MIT
Requires: polkit, systemd-udev
Source0: open3dscan-setup
Source1: org.open3dscan.setup.policy
%global debug_package %{nil}

%description
Fixed-action Raptor setup helper and authorization policy. No changes until requested.

%install
install -Dm755 %{SOURCE0} %{buildroot}/usr/libexec/open3dscan-setup
install -Dm644 %{SOURCE1} %{buildroot}/usr/share/polkit-1/actions/org.open3dscan.setup.policy

%files
%attr(0755,root,root) /usr/libexec/open3dscan-setup
%attr(0644,root,root) /usr/share/polkit-1/actions/org.open3dscan.setup.policy
