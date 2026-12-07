# Host protocol

`src/host_protocol.vh` documents the framing and every register. `cargo test` checks
`tool/src/protocol.rs` against it. This page covers how frames travel over the
Tang Primer 20K's network port.

## UDP, port 5346

One datagram carries one bus frame behind an 8-byte little-endian header:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | Magic (`0x4E`) |
| 1 | 1 | Flags: `0x02` = carry this out at most once |
| 2 | 2 | Sequence number, echoed in the reply |
| 4 | 2 | Bytes of reply after this header: expected in a request, actual in a reply |
| 6 | 2 | 0 in a request. In a reply: 0 = OK, 1 = the bus did not answer, 2 = already carried out and the reply is gone, 3 = bad request, or a WebSocket has the bus |

The sender repeats a request that gets no reply. The at-most-once flag is for
register writes and for reads that clear something.

## WebSocket, `/ws`

Binary messages carry the byte stream of the bus. Where one message ends means
nothing.
