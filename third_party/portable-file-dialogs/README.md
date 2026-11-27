# Portable File Dialogs

Source: https://github.com/samhocevar/portable-file-dialogs

Pinned revision: `c12ea8c9a727f5320a2b4570aee863bbede2a204`.
The header is unmodified. License: WTFPL v2, included in `COPYING`.
Header SHA-256: `5cb1e6e63af588a274c676519be4cd763ce77904632c58a5b1393b438d1c7c6a`.

Used only by the desktop app on macOS and Linux. macOS uses AppleScript;
Linux uses an installed Zenity-compatible helper or KDialog. Windows uses the
Common Item Dialog API directly for window ownership and file extensions.
Headless builds do not use this library.
