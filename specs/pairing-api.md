# Pairing API migration

Phone pairing uses the authenticated, encrypted mistlib link described in [link-protocol.md](link-protocol.md).
The loopback PC controls (open invite, QR, SAS approval, rejection, device revocation) are specified in [admin-api.md](admin-api.md).

The former LAN HTTPS/WSS, CA distribution, and HTTP pairing endpoints have been retired.
Invite secrets appear only in the protected QR SVG and its URL fragment, never in JSON responses or ordinary logs.
