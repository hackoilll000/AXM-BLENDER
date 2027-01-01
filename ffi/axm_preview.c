#define _POSIX_C_SOURCE 200809L
#include "axm_preview.h"
#include "axm_png.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

static const char* PREVIEW_HTML =
    "<!doctype html><html><head><meta charset='utf-8'><title>AXM-BLENDER v10.0 Studio</title>"
    "<style>body{margin:0;background:#0d1016;color:#e5e7eb;font-family:system-ui,sans-serif;display:flex;flex-direction:column;height:100vh}"
    "header{padding:10px 18px;background:#151922;border-bottom:1px solid #262c38;display:flex;gap:12px;align-items:center}"
    "button,select,input{background:#1f2532;color:#fff;border:1px solid #334155;border-radius:6px;padding:6px 10px;font-size:12px}"
    "main{flex:1;display:flex;align-items:center;justify-content:center;overflow:hidden}"
    "img{max-width:96%;max-height:92%;border-radius:8px;border:1px solid #262c38;background:#000}</style></head>"
    "<body><header><strong>AXM-BLENDER v10.0</strong>"
    "<select id='pass'><option>beauty</option><option>wireframe</option><option>depth</option><option>albedo</option><option>normal</option><option>object_id</option></select>"
    "<label>Time <input id='t' type='range' min='0' max='2' step='0.05' value='0'></label>"
    "<label>Orbit <input id='az' type='range' min='-180' max='180' step='5' value='35'></label>"
    "<button onclick='go()'>Render</button>"
    "<button onclick=\"document.getElementById('v').src='/contact.png?r='+Date.now()\">Contact Sheet</button>"
    "</header><main><img id='v' src='/frame.png?pass=beauty&t=0&az=35'></main>"
    "<script>function go(){var p=pass.value,ti=t.value,a=az.value;v.src='/frame.png?pass='+p+'&t='+ti+'&az='+a+'&r='+Date.now();}</script>"
    "</body></html>";

static void send_bytes(int fd, const char* ctype, const void* body, size_t len) {
    char hdr[256];
    int hlen = snprintf(hdr, sizeof(hdr),
        "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n",
        ctype, len);
    (void)write(fd, hdr, (size_t)hlen);
    if (len > 0) (void)write(fd, body, len);
}

static void send_file_png(int fd, const char* path) {
    FILE* fp = fopen(path, "rb");
    if (!fp) { send_bytes(fd, "text/plain", "missing", 7); return; }
    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (sz <= 0) { fclose(fp); return; }
    uint8_t* buf = (uint8_t*)malloc((size_t)sz);
    if (buf && fread(buf, 1, (size_t)sz, fp) == (size_t)sz) {
        send_bytes(fd, "image/png", buf, (size_t)sz);
    }
    free(buf);
    fclose(fp);
}

int axm_preview_serve(axm_scene_preset preset, int port, axm_pool* pool) {
    if (port <= 0) port = 4174;
    int sfd = socket(AF_INET, SOCK_STREAM, 0);
    if (sfd < 0) return 1;
    int opt = 1;
    setsockopt(sfd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons((uint16_t)port);
    if (bind(sfd, (struct sockaddr*)&addr, sizeof(addr)) < 0) { close(sfd); return 1; }
    if (listen(sfd, 8) < 0) { close(sfd); return 1; }

    printf("AXM-BLENDER v10.0.0 Zero-Node Preview Studio listening on http://127.0.0.1:%d\n", port);
    fflush(stdout);

    for (;;) {
        int cfd = accept(sfd, NULL, NULL);
        if (cfd < 0) break;
        char req[1024];
        ssize_t n = read(cfd, req, sizeof(req) - 1);
        if (n > 0) {
            req[n] = '\0';
            if (strstr(req, "GET /contact.png")) {
                axm_render_contact_sheet("outputs/_preview_sheet.png", 320, 180, pool);
                send_file_png(cfd, "outputs/_preview_sheet.png");
            } else if (strstr(req, "GET /frame.png")) {
                float t = 0.0f, az = 35.0f;
                const char* tp = strstr(req, "t=");
                if (tp) t = (float)atof(tp + 2);
                const char* ap = strstr(req, "az=");
                if (ap) az = (float)atof(ap + 3);
                axm_pass_mode pass = AXM_PASS_BEAUTY;
                if (strstr(req, "pass=wireframe")) pass = AXM_PASS_WIREFRAME;
                else if (strstr(req, "pass=depth")) pass = AXM_PASS_DEPTH;
                else if (strstr(req, "pass=albedo")) pass = AXM_PASS_ALBEDO;
                else if (strstr(req, "pass=normal")) pass = AXM_PASS_NORMAL;
                else if (strstr(req, "pass=object_id")) pass = AXM_PASS_OBJECT_ID;

                axm_scene sc;
                axm_scene_build_preset(&sc, preset, t, AXM_FLUID_WATER);
                axm_render_cfg cfg = axm_default_render_cfg();
                cfg.width = 640; cfg.height = 360; cfg.pass = pass;
                float rad = az * (float)(M_PI / 180.0);
                cfg.cam_eye = axm_v3(sinf(rad) * 8.2f, 3.8f, cosf(rad) * 8.2f);
                uint8_t* img = axm_render_frame(&sc, &cfg, pool, NULL);
                axm_write_png("outputs/_preview_frame.png", 640, 360, 3, img);
                free(img);
                axm_scene_free(&sc);
                send_file_png(cfd, "outputs/_preview_frame.png");
            } else {
                send_bytes(cfd, "text/html; charset=utf-8", PREVIEW_HTML, strlen(PREVIEW_HTML));
            }
        }
        close(cfd);
    }
    close(sfd);
    return 0;
}
