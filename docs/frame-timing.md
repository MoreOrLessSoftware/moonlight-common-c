# Frame timing format, v1

A client's record of when each video frame passed each point on its way from the network to the
screen, one row per frame. Clients write it so a host that traces sessions (Sunshine with
`MlSessionTrace`) can join it with its own trace of the same frames: the client sends it to the
host's `/sessiontrace` as the `client-pacing` part once the stream ends, and the host works out
where frames spent their time, from capture to the client's screen.

Clients keep their own, more detailed traces as well where they have them (moonlight-android's
frame pacer events, for example, go as the `client-events` part). This format is only what the
clients have in common.

## The file

CSV, UTF-8, lines ending in `\n` (a `\r` before it is ignored).

- The first line is `# moonlight frame timing v1`.
- Any line starting with `#` is a comment. Readers skip comments they don't know. These ones mean
  something:
  - `# session trace <id>`: the host's ID for the session being traced, as `/launch` or `/resume`
    gave it.
  - `# host clock rate: <ppm> ppm over <seconds> s`: how fast the host's clock ran against the
    client's, from `LiGetHostClockRate()`, written once clock sync has spanned 30 seconds
    (usually near the end of the file). Positive when the host's clock runs fast.
- The first line that isn't a comment names the columns. Readers find columns by name, so their
  order is up to the client, and a client may add columns of its own anywhere. Readers ignore
  columns they don't know.
- Every following line is one frame, in the order the client finished with them. Values are
  integers.

A renderer that starts again during a session (after a display change, say) may start a new
file. Each is sent as a segment of the part (`segment=1`, `2`, ...), each with its own first line
and column names, which are the same as the first segment's.

## Columns

All times are whole microseconds. `host_us` is on the host's clock; every other time is on the
client's `LiGetMicroseconds()` clock. A time that isn't known is 0.

| Column | Required | Meaning |
|---|---|---|
| `frame` | yes | The frame's number, counting up from 1 through the file. |
| `host_us` | yes | The frame's presentation time from the host (`DECODE_UNIT::presentationTimeUs`), which the host's trace is keyed by. |
| `capture_local_us` | yes | When the host captured the frame, on the client's clock: `LiGetHostTimeOnLocalClock()` of `host_us`. 0 without clock sync. |
| `first_packet_us` | yes | When the frame's first packet arrived (`DECODE_UNIT::receiveTimeUs`). |
| `last_packet_us` | yes | When the frame was complete, its last packet in (`DECODE_UNIT::enqueueTimeUs`). For a frame decoded before all of it arrived, when it was cut. |
| `decoded_us` | yes | When the decoder had finished the frame. |
| `arrival_us` | yes | When the frame was ready for the frame pacer to show: decoded, and on the GPU where the client waits for that. |
| `present_us` | yes | When the frame reached the screen, where the platform reports that; otherwise when it was handed to the display or compositor. 0 for a frame that was never shown. |
| `frame_bytes` | no | The frame's data size as it arrived. |
| `partial` | no | 0 for a whole frame, 1 if packets were lost, 2 if it was decoded before it had all arrived (cut at its deadline). |

The host takes these as stages: `first_packet_us - capture_local_us` and
`last_packet_us - capture_local_us` place the network, `last_packet_us` to `decoded_us` is
decoding, `decoded_us` to `arrival_us` the wait for it to be usable, `arrival_us` to `present_us`
the frame pacer's hold, and `present_us - capture_local_us` the whole way. A stage with a time
that isn't known is left out for that frame.
