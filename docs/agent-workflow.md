# From camera card to finished video with an agent

This is the workflow we use to make long walking, hiking and skiing videos from an Insta360 X5 with a coding agent (Claude Code, Codex or similar) doing the work and a person making the decisions. `insv-stabilize` covers the stitching, stabilization and checks; the other steps use common tools (ffmpeg, a speech recognizer, a GPS track from a sports watch) and small scripts the agent writes for the project. Russian version: [agent-workflow.ru.md](agent-workflow.ru.md).

Roles: the person shoots, marks what to keep and approves; the agent copies, measures, proposes, renders, checks and writes texts. Every decision point below is a short form or page the person answers in one go, not a long chat.

## 0. Machines and limits

- Heavy work (decoding 2 x 2880x2880 HEVC, rendering, speech recognition) goes to a desktop or a spare PC. A fanless laptop overheats on renders that take an hour.
- Keep renders at 3 threads or less on a shared machine, and one render per piece: decide up front which machine renders which piece.
- Long jobs are started detached from the terminal session (a scheduled task, `nohup`, a service) so they survive a dropped SSH connection, and they write a log the agent can read.

## 1. Intake: copy and verify

1. Copy the whole card: `.insv` (both lenses in one file), `.lrv` proxies (low-resolution, both lenses side by side), `.insp` photos.
2. Verify every copy by size and MD5 against the card before anything is deleted from the card. Never delete from the card without the owner's explicit request.
3. Check each clip: `insv-stabilize info clip.insv` must show a 1 kHz gyro, two video streams and the lens calibration. A clip without the trailer was cut or copied wrong.
4. Get the GPS track of the same outing from the sports watch (GPX or FIT). The X5 has no GPS of its own.

## 2. Read what the camera recorded

- `insv-stabilize meta out/ clip.insv` dumps gyro/accelerometer, per-frame exposure, start time in UTC with millisecond precision and the frame count.
- Use the UTC start time and the frame times to place every clip on the GPS track exactly, without matching pictures by eye. Store one table: clip, start and end in UTC, distance and altitude along the track.
- From the gyro: shaky parts, moments when the camera is handled (fast rotations while standing), turns of the trail. From exposure: light changes (forest to open view), dark parts.

## 3. Speech: transcript and voice notes

1. Extract audio from the `.lrv` proxies (faster than the full files) and transcribe all clips with a local speech recognizer (for example faster-whisper large-v3-turbo). Keep word timestamps.
2. The operator can leave instructions for the editing agent while filming: a keyword followed by the note ("Agent, cut from here", "Agent, show the skis"). Search the transcript for the keyword and its misrecognized variants, and list every note with time and clip.
3. Transcripts are drafts. Lines for subtitles get a second pass (step 9).

## 4. Script draft (decision 1)

The agent proposes: target length, which parts of the day go in, a teaser, what it will do with every voice note, unclear conversations. The person answers on one page or form.

## 5. Selection on a review page (decision 2)

Do not ask the person to type time codes. Build a local review page that plays the proxy in a 360 viewer and lets the person mark segments (in/out), a moment, the direction and width of the view and a comment. Save marks to a JSON file the agent reads. Ask the remaining questions on the same page as sections with answer cards.

## 6. Frame format before rendering (decision 3)

For every mark render one still in 2-4 variants of direction, pitch and width (for example view straight ahead 150 deg Pannini, towards the companion, down at the skis). Show them as one contact sheet with the agent's proposal. Rules that worked for us:

- Pick the view after shooting by meaning: look where the speech points (at the skis when talking about skis), follow a passing car or a person walking around the camera.
- Wide Pannini (about 150 deg) for walking ahead, so the operator's back does not fill the frame; turn half-way to a companion during a conversation.
- No zooming in and out inside a piece; cuts between pieces.

## 7. Render the pieces

Write an edit list (JSON): for each piece the clip, range, view keys (time, yaw, pitch, fov, projection) and the reason for each view. Render with the engine, one job per piece:

```bash
insv-stabilize run piece_07.json --steps lag,plan,render --views ahead
```

Look at each finished piece as a contact sheet (a frame every 2 s): who is in the frame, did a person leave it, is a head stuck in the middle of the frame for a minute.

## 8. Checks

- `insv-stabilize check sway piece.mp4`: roll jitter <= 0.07 deg per frame, no roll jumps > 1 deg.
- `insv-stabilize check tilt piece.mp4`: horizon by trunks and poles, about 1 deg of meter noise.
- `insv-stabilize check seam piece_work`: compare seam numbers before and after any change of parameters.
- `insv-stabilize check compare piece.mp4 --reference studio_view.mp4` if you have an Insta360 Studio export of the same view.
- Shooting problems are not engine bugs: near objects on the seam (closer than 0.6-0.8 m) show parallax. Tell the operator to keep one lens forward and the other on the companion next time.

## 9. Subtitles

In parallel with rendering: re-transcribe unclear lines with a vocabulary of names and places, check doubtful fragments by listening again, read the result for meaning. One phrase per subtitle, up to about 44 characters per line, split long phrases by meaning. Drop a word you cannot hear instead of guessing; show the doubtful lines to the person with their times.

## 10. Assembly and preview (decision 4)

Join the pieces with ffmpeg (`-f concat -c copy` when the pieces share codec settings), add the title card and the end card (a dark map with the glowing route from the GPS track works well), quiet music only on the cards if at all, loudness normalization as the last step. Render a 1080p preview first. Before showing it, run a self-check: contact sheet every 2 s, cut points, piece lengths, subtitle timing. Corrections come back as marks on the preview page; only changed pieces are rendered again.

## 11. Publishing texts (decision 5)

After the preview is approved, one form: title (place plus numbers: distance, climb, time), thumbnail candidates as a numbered sheet of frames without subtitles, description with chapters from the edit list, tags. Upload as private; the person publishes.

## 12. Final render and cleanup

Final render with the same assembly script at full resolution, a 60 s test first. Check the result with ffprobe before upload. After publishing, delete intermediate exports and previews as agreed; keep the camera originals until the owner says otherwise.

## Mistakes that cost us time

- ffmpeg reads without `-fps_mode passthrough` shift frames by one and break gyro sync.
- Cutting `.insv` with `ffmpeg -c copy` drops the telemetry; use `insv-stabilize trim`.
- Background job chains started from the agent's own shell die with the session; start them detached.
- Copies of large files without a checksum: a disk that drops off during writing leaves a truncated mp4 that still has a plausible size.
