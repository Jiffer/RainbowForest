# Rainbow Forest v2: column to sound-engine messages (DRAFT)

Every column (old ISL29125 hardware or new TCS34725 hardware) classifies its own
sensors into note colors and sends the same message. The sound engine (Pd or Max) only
ever sees note colors, so it cannot tell which hardware produced a column.

## Transport

- UDP, OSC 1.0 packets (one message per packet), over local WiFi.
- Default destination port: **8000**.
- Test setup: the column board runs its own WiFi access point and sends to the
  broadcast address `192.168.4.255`, so no IP address needs configuring.
- Museum setup: to be decided (a dedicated router, and either a fixed IP for the Mac or
  broadcast). Whatever is chosen only changes where the packets go, not their content.

## Note colors

| value | color  | instrument (from the original) |
|-------|--------|--------------------------------|
| 0     | empty  | no note on the hook            |
| 1     | red    | banjo                          |
| 2     | yellow | trombone                       |
| 3     | green  | flute                          |
| 4     | cyan   | percussion                     |
| 5     | blue   | violin                         |

Rows 0 to 6 are the notes C D E F G A B. Columns are numbered 0 to 15.

## Messages

### `/rf/col  <column> <row0> <row1> <row2> <row3> <row4> <row5> <row6>`

All int32. The complete state of one column.

- `column`: 0 to 15.
- `row0`..`row6`: note color 0 to 5, row 0 first.

Example: column 3 with a red note on row 0 and a blue note on row 4 is
`/rf/col 3 1 0 0 0 5 0 0`.

**When it is sent**

- Immediately when any cell in the column changes.
- Plus a full refresh every 3 seconds even if nothing changed.

The same message is used for both, and it always carries the whole column. A dropped
packet, or a Mac that was restarted, corrects itself within one refresh interval. The
receiver should simply store the latest values per column.

### Reserved, not final

| address | direction | purpose |
|---------|-----------|---------|
| `/rf/raw <column> <row> <c> <r> <g> <b>` | column to Mac | optional debug: raw sensor counts for one cell (`c` is 0 on old hardware) |
| `/rf/led ...`                            | Mac to column | lights; format not decided. Input only for now. |

## Receiving in Pd

```
[netreceive -u -b 8000]
|
[oscparse]
|
[list trim]
|
[route rf]
|
[route col]
|
[unpack f f f f f f f f]      column, then rows 0..6
```

`[oscparse]` splits `/rf/col` into the symbols `rf col`, which is why the two
`[route]` objects are used. In Max, `[udpreceive 8000]` into `[route /rf/col]` does the
same job.

## Mock sender for testing

`Firmware/udp_osc_test/udp_osc_test.ino` pretends to be column 0 on a bare ESP32, with
no sensors attached. It starts its own WiFi network, sends `/rf/col` every 3 seconds,
and can make one cell change color randomly so updates are visible. See the comment at
the top of that file.
