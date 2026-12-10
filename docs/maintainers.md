---
title: Maintainers
description: Updating submodule patches, exporting the scene, publishing a release, regenerating media and the docs site.
---

# Maintainers

Tasks for whoever changes the robot, the scene or the docs. Users of the demo do not need
this page.

## Submodules and patches

Changes the demo needs in a submodule, but that are not upstream yet, live in
`patches/<submodule>.patch` and are applied by `pixi run patch-submodules`.

=== "Change a patch"

    Edit files inside the submodule, then regenerate its patch from the pinned commit:

    ```bash
    git -C scout_piper_robot diff > patches/scout_piper_robot.patch
    git add patches/scout_piper_robot.patch
    ```

    Check that it applies to a clean checkout:

    ```bash
    git -C scout_piper_robot stash
    pixi run patch-submodules
    git -C scout_piper_robot stash drop
    ```

=== "Move a submodule to a newer commit"

    ```bash
    git -C scout_piper_robot checkout -- .        # drop the applied patch
    git -C scout_piper_robot fetch
    git -C scout_piper_robot checkout <commit>
    pixi run patch-submodules                     # must report "applied"
    git add scout_piper_robot
    ```

    If the patch no longer applies, rebase the changes by hand and regenerate the patch.
    Once a change lands upstream, delete it from the patch.

!!! info "Submodule working trees are not tracked"
    `.gitmodules` sets `ignore = dirty`, so the applied patches and the submodules' build
    folders do not show up in `git status`. Only the pinned commit is recorded.

## Exporting the scene

The packaged scene is built from the source scene, which lives outside this repository.

```bash
pixi run sim                 # with configs/scene.yaml: usd.scene set to the source scene
pixi run open-stage
pixi run scene-setup         # rebuild the override layer from configs/scene.yaml: authoring
pixi run check-scene         # measure the stage and gate it against configs/
pixi run export-scene        # stops the sim and packages into release/bio_demo_scene
pixi run export-validate     # fingerprint, validate and checksum with plain usd-core: must print OK
```

`export-validate` runs outside the simulator on purpose: open layers in a running
simulator carry physics writebacks.

## Publishing a release

```bash
cd release
tar czf bio_demo_scene.tar.gz bio_demo_scene
sha256sum bio_demo_scene.tar.gz > bio_demo_scene.tar.gz.sha256
```

=== "GitHub CLI"

    ```bash
    gh release create v0.1.0 \
      release/bio_demo_scene.tar.gz release/bio_demo_scene.tar.gz.sha256 \
      --title "bio_demo v0.1.0" --notes-file docs/release-notes.md
    ```

=== "Browser"

    **Releases → Draft a new release**, tag `v0.1.0`, paste `docs/release-notes.md`, attach
    `bio_demo_scene.tar.gz` and `bio_demo_scene.tar.gz.sha256`, publish.

!!! note "Asset size"
    GitHub release assets may be up to 2 GiB each; the scene archive is about 1.6 GB. Keep
    the file names unchanged: the download links in Getting started use
    `releases/latest/download/<name>`.

## Regenerating the demo media

From a new trial `T=outputs/<trial>`:

```bash
# side-by-side video, 3× speed
ffmpeg -i $T/room.mp4 -i $T/wrist.mp4 -filter_complex \
  "[0]scale=960:540,setsar=1[a];[1]scale=720:540,setsar=1[b];[a][b]hstack,setpts=PTS/3,fps=30,format=yuv420p" \
  -an -c:v libx264 -preset slow -crf 27 -movflags +faststart docs/media/demo.mp4

# README GIF, 12× speed
ffmpeg -i $T/room.mp4 -i $T/wrist.mp4 -filter_complex \
  "[0]scale=960:540,setsar=1[a];[1]scale=720:540,setsar=1[b];[a][b]hstack,setpts=PTS/12,fps=8,scale=760:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=96:stats_mode=diff[p];[s1][p]paletteuse=dither=bayer:bayer_scale=5:diff_mode=rectangle" \
  docs/media/demo.gif
```

Keep GIFs under ~6 MB so the README loads quickly.

## Docs site

The site is built with [Zensical](https://zensical.org) from `docs/` and `zensical.toml`,
in its own small environment:

```bash
pixi run -e docs docs-serve     # live preview at http://localhost:8000
pixi run -e docs docs-build     # static site in site/
```

`.github/workflows/docs.yml` deploys it to GitHub Pages on every push to `main` that touches
the docs. One-time setup: repository **Settings → Pages → Source: GitHub Actions**.

If the live page looks like plain Markdown (no teal header, `!!! note` blocks left as text,
`.md` links and relative media), Pages is still building `docs/` with Jekyll through the
legacy *pages build and deployment* workflow. Check **Settings → Pages → Build and
deployment → Source** is **GitHub Actions**, then re-run **Documentation** from the Actions
tab. `site_url` in `zensical.toml` must stay `https://<owner>.github.io/<repo>/` so the
project-site base path is correct.
