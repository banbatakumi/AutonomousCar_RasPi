/// <reference types="vite/client" />

/** この GUI をビルドしたコードの版（`vite.config.ts` の `guiVersion`。`src/version.ts` が Pi の版と比べる） */
declare const __GUI_VERSION__: { commit: string; dirty: string }
