import { defineConfig } from "vite";
import vue from "@vitejs/plugin-vue";

export default defineConfig({
  plugins: [vue()],
  optimizeDeps: {
    include: [
      "three",
      "three/examples/jsm/controls/OrbitControls.js",
      "three/examples/jsm/loaders/STLLoader.js",
      "three/examples/jsm/utils/BufferGeometryUtils.js",
      "occt-import-js",
      "@xterm/xterm",
      "@xterm/addon-fit",
    ],
  },
  server: {
    port: 5173,
    proxy: {
      "/api": {
        target: "http://127.0.0.1:8770",
        ws: true,
        configure(proxy) {
          // A reload closes the browser socket while a snapshot is still being
          // forwarded. Node reports that as EPIPE; the page opens a new stream.
          proxy.on("proxyReqWs", (_proxyReq, _req, socket) => {
            const emit = socket.emit.bind(socket);
            socket.emit = ((event: string | symbol, ...args: unknown[]) => {
              const error = args[0] as { code?: string } | undefined;
              if (event === "error" && (error?.code === "EPIPE" || error?.code === "ECONNRESET")) {
                return true;
              }
              return emit(event, ...args);
            }) as typeof socket.emit;
          });
        },
      },
    },
  },
});
