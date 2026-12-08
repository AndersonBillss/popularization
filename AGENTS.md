# Project Guidance

## AI role and article text

This repository supports a writing-class popularization assignment. The student is the sole author of the article prose. AI may help with document parsing, HTML and CSS layout, accessibility of interface elements, and code for user-requested interactives.

Do not write, rewrite, proofread, correct, paraphrase, summarize, or otherwise alter text from the DOCX in the Markdown or HTML article. When moving text between formats, preserve the author's wording, order, punctuation, and headings. Preserve unusual characters or apparent errors from the source rather than silently repairing them. Do not add article captions, descriptions, transitions, or other prose. For interface copy, use wording already supplied by the author when suitable; keep new interface labels brief and add them only when requested.

## Project files

- `docs/` contains DOCX drafts and generated Markdown/image assets. Use the draft the user identifies, or the newest DOCX when they ask for the latest draft. Keep older drafts unless asked to remove them.
- `build_markdown.py` converts a DOCX into Markdown, preserving hyperlinks and tables, and extracts embedded images. By default it chooses the newest DOCX in `docs/`, writes `docs/popularization-draft.md`, and puts image files in `docs/popularization-draft-assets/`.
- `index.html` is the canonical, hand-maintained blog page. It contains the article layout, theme, and interactive demos; site images are stored in the root `assets/` directory. It is not a generated build artifact.
- `sausage-link-demo.js` implements the sausage-link simulation loaded by `index.html`.
- `cpu-gpu-demo.js` animates the CPU/GPU task comparison in `index.html`.
- `cosserat-rod-demo/` contains the Stable Cosserat solver source and its Vite build; generated browser-ready JS and CSS live in `cosserat-rod-demo/static/`.

## GitHub Pages

This project is deployed as a static GitHub Pages site. Keep the page client-side; do not introduce server-side requirements. The publishing source or workflow artifact must include the root `index.html`, `sausage-link-demo.js`, `cpu-gpu-demo.js`, and every local asset they reference, including the generated Cosserat files in `cosserat-rod-demo/static/`. Use relative URLs so the site works under a repository subpath, and keep external CDN imports pinned and documented. Choose a publishing source that does not expose draft DOCX files under `docs/` if they should remain private.

## Updating the article

Run `python build_markdown.py` to refresh the Markdown from the newest DOCX. To choose a specific draft, run `python build_markdown.py "docs/Draft Name.docx"`.

When the DOCX changes, update the Markdown as requested, then make only targeted changes to the corresponding article sections in `index.html`. Do not regenerate or replace the whole HTML page from the DOCX: that would discard the hand-maintained layout or interactive work. Preserve the local image assets and the script reference to `sausage-link-demo.js`.

The DOCX uses two interactive markers: `{{interactive Cosserat rod demo}}` refers to the Cosserat rod demo, and `{{interactive sausage-link demo}}` refers to the sausage-link demo. In the HTML, replace each marker with the corresponding demo markup rather than displaying the marker itself. `{{Demonstration of CPU vs GPU}}` refers to the CPU/GPU task-parallelism visualization in `cpu-gpu-demo.js`.

## Interactive demo

The demo uses Three.js and Jolt Physics from CDNs, so it needs network access and should be served over HTTP for its JavaScript module to load. Keep its visual styling consistent with the green palette in `index.html`.

The sausage-link simulation uses fixed gravity `50.0 m/s^2`, linear damping `0.70`, and angular damping `0.70`; its other fixed settings are `18` segments, tip max pull `7.0 m`, and link follow speed `12 m/s`. The Cosserat simulation source is in `cosserat-rod-demo/src/`; rebuild its static files with `npm ci` and `npm run build` from that folder after source changes. The Cosserat simulation uses gravity `50.0 m/s^2`; its fixed settings are axial stiffness `4.5e5`, bend/twist stiffness `8.75e4`, `20` segments, tip weight off, `6` solver iterations, velocity damping `0.998`, tip max pull `7.0 m`, and link follow speed `12 m/s`. The current camera uses zoom `2.50` and height `6.8`; its initial viewing orientation is set before applying the height offset. Both demos use a fixed grab radius of `0.30 m` and select the closest link within that radius. It supports dragging a rod link, Pause/Resume, and Reset rod. Keep the camera fixed and other settings hardcoded unless the user asks for temporary controls or different values.
