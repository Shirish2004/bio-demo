# Media

Images and videos used by the documentation. Every file comes from the simulator; the
trial media come from the run
`trial-20261210-172751-task-graspnet_guided-sam3-s0-slab-pick-hood-place`
(SAM3 detection, GraspNet-guided grasp, seed 0).

| File | Source |
|---|---|
| `demo.mp4` | `room.mp4` and `wrist.mp4` of the trial side by side, 3× speed |
| `demo.gif` | The same, 12× speed, for inline display |
| `room_pick_place.jpg` | Room camera at the pick and at the place |
| `wrist_sequence.jpg` | Wrist camera: look, grasp selection, carry, place |
| `sam3_detection.png`, `graspnet_grasps.png` | Perception overlays written by the trial |
| `tour.mp4`, `tour.gif` | `pixi run tour`, re-encoded at 720p / 10 s excerpt |
| `scene_*.jpg` | `pixi run preview` stills |

To regenerate `demo.mp4` from a new trial:

```bash
T=outputs/<trial>
ffmpeg -i $T/room.mp4 -i $T/wrist.mp4 -filter_complex \
  "[0]scale=960:540,setsar=1[a];[1]scale=720:540,setsar=1[b];[a][b]hstack,setpts=PTS/3,fps=30,format=yuv420p" \
  -an -c:v libx264 -preset slow -crf 27 -movflags +faststart docs/media/demo.mp4
```

and the GIF:

```bash
ffmpeg -i $T/room.mp4 -i $T/wrist.mp4 -filter_complex \
  "[0]scale=960:540,setsar=1[a];[1]scale=720:540,setsar=1[b];[a][b]hstack,setpts=PTS/12,fps=8,scale=760:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=96:stats_mode=diff[p];[s1][p]paletteuse=dither=bayer:bayer_scale=5:diff_mode=rectangle" \
  docs/media/demo.gif
```
