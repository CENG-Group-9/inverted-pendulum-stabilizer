#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "esp_http_server.h"

namespace pendulum::firmware {

// WebSocket server on the ESP-IDF HTTP server: text messages, several clients at once.
// Callbacks run on the HTTP server task.
class WebSocketServer final {
public:
    // Called after a client finished the WebSocket handshake
    using ConnectHandler = std::function<void()>;
    // Called for every line of a received text message; a non-empty result goes back to the sender
    using LineHandler = std::function<std::string(const std::string& line)>;

    WebSocketServer(ConnectHandler on_connect, LineHandler on_line);

    WebSocketServer(const WebSocketServer&) = delete;
    WebSocketServer& operator=(const WebSocketServer&) = delete;

    void start(std::uint16_t port, const char* path);

    // Sends every line as its own text message to every WebSocket client. Never waits on the
    // network: the sending runs on the server task. Lines are dropped while earlier ones are
    // still queued, so a stalled server task never piles up memory.
    void broadcast(std::vector<std::string> lines);

    // For the status log: WebSocket clients seen by the last broadcast, lines received so far
    [[nodiscard]] int client_count() const { return client_count_.load(); }
    [[nodiscard]] unsigned received_line_count() const { return received_line_count_.load(); }

private:
    struct BroadcastJob {
        WebSocketServer* server;
        std::vector<std::string> lines;
    };

    static esp_err_t handle_request(httpd_req_t* request);
    static esp_err_t handle_handshake_done(httpd_req_t* request);
    static void run_broadcast(void* argument);

    ConnectHandler on_connect_;
    LineHandler on_line_;
    httpd_handle_t handle_{nullptr};
    std::uint16_t max_clients_{0};
    std::string path_;
    std::atomic<int> pending_jobs_{0};
    // Sockets whose send failed and whose close is pending; used on the server task only
    std::vector<int> closing_fds_;
    std::atomic<int> client_count_{0};
    std::atomic<unsigned> received_line_count_{0};
};

} // namespace pendulum::firmware
