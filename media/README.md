# Landing animation

`landing_animation.gif` is the inline README preview: 800 × 450 pixels, approximately 18 seconds at 10 fps, with a 96-color palette. `landing_animation_preview.png` is a static alternative.

The GIF was converted from the original high-resolution MP4. Generated MP4 files are excluded from Git. The GIF and PNG retain the reference clip's Saturn V imagery; attribution is recorded in the root README.

After rendering a new MP4 with `generate_landing_animation`, convert it with FFmpeg from the repository root:

```text
ffmpeg -i outputs/landing_animation.mp4 -filter_complex "[0:v]fps=10,scale=800:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96:stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=3:diff_mode=rectangle" -loop 0 -y media/landing_animation.gif
```

Adjust the scale and frame rate to balance readability and download size. Review the GIF before replacing the checked-in media.
