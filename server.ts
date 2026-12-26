import express from 'express';
import path from 'path';
import { fileURLToPath } from 'url';
import { createServer as createViteServer } from 'vite';
import { registerAxmMcpServer } from './mcp/axm_mcp.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));

async function startServer() {
  const app = express();
  app.use(express.json({ limit: '2mb' }));

  // Register AXM MCP Server tools
  registerAxmMcpServer(app);

  const vite = await createViteServer({
    server: { middlewareMode: true },
    appType: 'spa',
  });

  app.use(vite.middlewares);

  app.use('*', async (req, res, next) => {
    try {
      const url = req.originalUrl;
      const htmlPath = path.resolve(__dirname, 'index.html');
      let template = await vite.transformIndexHtml(url, fs.readFileSync(htmlPath, 'utf-8'));
      res.status(200).set({ 'Content-Type': 'text/html' }).end(template);
    } catch (e: any) {
      vite.ssrFixStacktrace(e);
      next(e);
    }
  });

  const port = 3000;
  app.listen(port, '0.0.0.0', () => {
    console.log(`[AXM-BLENDER Server] Running on http://localhost:${port}`);
  });
}

import fs from 'fs';
startServer();
