The ext2 and PXE images install ca-certificates.crt as /etc/ssl/certs/ca-certificates.crt
inside the image. Systems mounting the volume at /ext2 expose it under /ext2/etc.

Source [curl's Mozilla CA extract](https://curl.se/docs/caextract.html), 2026-12-03,
Mozilla Public License 2.0. The unmodified PEM includes its license notice.
SHA-256 e356a5219f234da64b8589947e3a6f1ed9fc0906358c8d354d804bf3c0ff2f12.

For updates, verify the new PEM against the checksum published by curl,
replace assets/ca-certificates.crt and update this record before rebuilding.
