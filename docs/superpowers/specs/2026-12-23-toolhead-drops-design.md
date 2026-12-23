# The frames the toolhead drops, reported (#110)

## Intent

A frame received into the full ring of the toolhead is said on the consoles, in production images
too. The main board already says its own (`can rx dropped N`).

## Approaches

- A: the count stays behind the bench command `!th rx`. No code; production stays silent.
- B: a message of its own, sent when the count changes. **Chosen.** A report lost at a bus-off
  comes back only with the next drop.
- C: a byte more in `HELLO_TOOLHEAD`. It is not lost, but the handshake changes length: a main
  board of the new build ignores the hello of an older toolhead and stays in `INIT`, not `ERROR`.

## Behaviour

- `TOOLHEAD_DROPPED`, identifier `0x020`, from the toolhead, 4 bytes: the frames its receive ring
  refused since boot, little-endian. It loses the bus to every other message of the link.
- The toolhead sends it when the count differs from the last one the controller accepted, in any
  state, at most once a second.
- The main board says `toolhead can rx dropped N` on both consoles for each one. Nothing else
  changes: no stop, no state.

## Changes

- `lib/proto`: the message, its length checked by `classify()`.
- `hal::ICanBus`: `droppedFrames()`, which both targets already have; the virtual bus gets it.
- `lib/toolhead`: the send, in `poll()`. `lib/app`: the line.
- `link.md`: the message. ADR 0024: why not the hello.
- Host tests: the message in `test_proto`; a full ring of the toolhead to the line of the main board
  in `test_skeleton`.

`!th rx` stays.

## Bench, after approval

`-bench` images, the toolhead updated with `UPDATE_TOOLHEAD`, at rest, `!th stall 800`. About 16
hellos and `SYNC`s arrive at a ring of 8. Expected, and written in #110 before the run:
`toolhead can rx dropped N` within 2 s of the stall ending, `N` above 0, and `!th rx` reading the
same number.
