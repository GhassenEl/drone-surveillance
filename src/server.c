/*
 * Serveur HTTP local pour le dashboard drone.
 * Windows: Winsock2 | Linux/macOS: BSD sockets
 */
#include "sim.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#pragma comment(lib, "ws2_32.lib")
typedef SOCKET sock_t;
#define CLOSESOCK closesocket
#define SOCK_ERR SOCKET_ERROR
static void sleep_ms(unsigned ms) { Sleep(ms); }
#else
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
typedef int sock_t;
#define INVALID_SOCKET (-1)
#define CLOSESOCK close
#define SOCK_ERR (-1)
static void sleep_ms(unsigned ms) { usleep(ms * 1000); }
#endif

#define PORT 5055
#define BUF_SIZE 8192
#define JSON_SIZE 2048

static SimState g_sim;

static int load_file(const char *path, char **out, long *out_len) {
  FILE *f = fopen(path, "rb");
  if (!f) return 0;
  fseek(f, 0, SEEK_END);
  long n = ftell(f);
  fseek(f, 0, SEEK_SET);
  char *buf = (char *)malloc((size_t)n + 1);
  if (!buf) { fclose(f); return 0; }
  if (fread(buf, 1, (size_t)n, f) != (size_t)n) { free(buf); fclose(f); return 0; }
  buf[n] = '\0';
  fclose(f);
  *out = buf;
  *out_len = n;
  return 1;
}

static void send_all(sock_t c, const char *data, int len) {
  int sent = 0;
  while (sent < len) {
    int n = send(c, data + sent, len - sent, 0);
    if (n <= 0) break;
    sent += n;
  }
}

static void http_response(sock_t c, int code, const char *ctype, const char *body, int body_len) {
  char hdr[512];
  const char *msg = (code == 200) ? "OK" : (code == 404) ? "Not Found" : "Error";
  int hlen = snprintf(hdr, sizeof(hdr),
    "HTTP/1.1 %d %s\r\n"
    "Content-Type: %s; charset=utf-8\r\n"
    "Content-Length: %d\r\n"
    "Connection: close\r\n"
    "Access-Control-Allow-Origin: *\r\n"
    "Cache-Control: no-store\r\n"
    "\r\n",
    code, msg, ctype, body_len);
  send_all(c, hdr, hlen);
  if (body && body_len > 0) send_all(c, body, body_len);
}

static void handle_client(sock_t client) {
  char req[BUF_SIZE];
  int n = recv(client, req, sizeof(req) - 1, 0);
  if (n <= 0) { CLOSESOCK(client); return; }
  req[n] = '\0';

  if (strncmp(req, "GET /api/status", 15) == 0) {
    sim_step(&g_sim, 0.5);
    char json[JSON_SIZE];
    int jlen = sim_to_json(&g_sim, json, sizeof(json));
    if (jlen < 0) jlen = 0;
    if (jlen >= (int)sizeof(json)) jlen = (int)sizeof(json) - 1;
    http_response(client, 200, "application/json", json, jlen);
  } else if (strncmp(req, "GET / ", 6) == 0 || strncmp(req, "GET /index.html", 15) == 0) {
    char *html = NULL;
    long hlen = 0;
    const char *paths[] = {
      "www/index.html",
      "../www/index.html",
      "drone-surveillance/www/index.html",
      NULL
    };
    int ok = 0;
    for (int i = 0; paths[i]; i++) {
      if (load_file(paths[i], &html, &hlen)) { ok = 1; break; }
    }
    if (ok) {
      http_response(client, 200, "text/html", html, (int)hlen);
      free(html);
    } else {
      const char *err = "<h1>index.html introuvable</h1><p>Lance depuis le dossier drone-surveillance</p>";
      http_response(client, 404, "text/html", err, (int)strlen(err));
    }
  } else {
    const char *err = "Not Found";
    http_response(client, 404, "text/plain", err, (int)strlen(err));
  }
  CLOSESOCK(client);
}

int main(void) {
#ifdef _WIN32
  WSADATA wsa;
  if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
    fprintf(stderr, "WSAStartup failed\n");
    return 1;
  }
#endif

  sim_init(&g_sim);

  sock_t server = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  if (server == INVALID_SOCKET) {
    fprintf(stderr, "socket() failed\n");
    return 1;
  }

  int yes = 1;
  setsockopt(server, SOL_SOCKET, SO_REUSEADDR, (const char *)&yes, sizeof(yes));

  struct sockaddr_in addr;
  memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_port = htons(PORT);
  addr.sin_addr.s_addr = htonl(INADDR_ANY);

  if (bind(server, (struct sockaddr *)&addr, sizeof(addr)) == SOCK_ERR) {
    fprintf(stderr, "bind(%d) failed — port déjà utilisé ?\n", PORT);
    CLOSESOCK(server);
    return 1;
  }
  if (listen(server, 8) == SOCK_ERR) {
    fprintf(stderr, "listen() failed\n");
    CLOSESOCK(server);
    return 1;
  }

  printf("╔══════════════════════════════════════════╗\n");
  printf("║  Drone Surveillance — serveur web (C)    ║\n");
  printf("╚══════════════════════════════════════════╝\n");
  printf("Ouvre : http://localhost:%d\n", PORT);
  printf("API   : http://localhost:%d/api/status\n", PORT);
  printf("Ctrl+C pour arrêter.\n\n");

  for (;;) {
    struct sockaddr_in cli;
    socklen_t clen = sizeof(cli);
    sock_t client = accept(server, (struct sockaddr *)&cli, &clen);
    if (client == INVALID_SOCKET) continue;
    handle_client(client);
  }

  CLOSESOCK(server);
#ifdef _WIN32
  WSACleanup();
#endif
  return 0;
}
