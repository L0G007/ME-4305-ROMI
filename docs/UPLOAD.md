# Update the GitHub Pages Site

Merge this `docs/` folder into the existing repository-root `docs/` folder. Include
the hidden `.nojekyll` file. Keep the video files you already uploaded.

## Video Links

The demo links on `docs/evidence/index.html` are read from `docs/project-data.js`.

- If you already added the official demo URL or updated any practice links on GitHub,
  keep your existing `docs/project-data.js` when uploading the rest of this ZIP.
- If you are using the bundled copy, set the empty `official.url` field to the exact
  view URL or file path of your uploaded official video. The bundled practice links
  are the three SharePoint links you supplied. Replace them in Run 1, Run 2, Run 3
  order if you want those buttons to link to your new uploads.
- A path stored in the configuration is relative to `docs/`. For example, use
  `videos/WHEELSON_OfficialRUN.mov` if the file is actually at
  `docs/videos/WHEELSON_OfficialRUN.mov`.

Open the [Demonstration Videos section](evidence/index.html#demonstration-videos) on
the published site and confirm all four links play with the grader's permissions.

## Included

The ZIP contains the approved portfolio and writeup, task and state diagrams,
editable Draw.io and figure generation files, original robot report, trial CSV,
historical profiler output, and the reproducible report analysis. The separately
uploaded videos are hosted outside this ZIP.
