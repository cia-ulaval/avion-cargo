import { resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { defineConfig } from "vite";
import vue from "@vitejs/plugin-vue";

const sharedUiRoot = fileURLToPath(new URL(".", import.meta.url));
// The shared Vite process is started by Tauri with the selected app directory.
const appRoot = resolve(process.env.AVION_UI_APP_DIR ?? process.cwd());

export default defineConfig({
  root: appRoot,
  envDir: appRoot,
  plugins: [vue()],
  clearScreen: false,
  server: {
    host: "0.0.0.0",
    port: 1421,
    strictPort: true,
    fs: { allow: [appRoot, sharedUiRoot] },
  },
  build: {
    outDir: resolve(sharedUiRoot, "dist"),
    emptyOutDir: true,
  },
});
