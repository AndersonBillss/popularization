# Cosserat rod demo

This is the source for the Stable Cosserat rod simulation embedded beneath the sausage-link demo in the project root `index.html`. The student-authored article text remains in `index.html`; this folder contains simulation code and interface styling only.

## Build

Run `npm ci` in this folder, then `npm run build`. Vite and TypeScript emit the static files `static/cosserat-rod-app.js` and `static/cosserat-rod-app.css`, which the root page loads with relative paths. Deploy the project root with these generated files included. The generated JS bundle includes its React, Three.js, and React Three Fiber runtime dependencies; no server or remote JavaScript imports are required.

The rod solver and its controls are adapted from the source project in this folder. The source project's license is included as `LICENSE`; the Stable Cosserat Rods algorithm is attributed in the interface and is described by `ALGORITHM.md`.
