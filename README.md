# Project page

The page at <https://frostlab.byu.edu/trochoids/>. Every push to this branch builds and publishes it.

Needs Node 22.18 or newer.

```bash
npm install
npm run dev
```

Then open <http://localhost:4321/trochoids/>. `npm run check` checks the types, `npm test` compares the page's solver with the C++ library, and `npm run build` builds the page to `dist/`.
