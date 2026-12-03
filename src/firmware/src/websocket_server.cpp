#include "websocket_server.h"

#include <algorithm>
#include <memory>
#include <utility>

#include "esp_log.h"
#include "lwip/sockets.h"

namespace pendulum::firmware {

namespace {

constexpr const char* kLogTag{"websocket"};

// Phone, PC and one spare; each socket costs RAM and lwIP allows 16 in total
constexpr std::uint16_t kMaxClients{4};
// Commands are short lines; anything bigger is not from the app
constexpr std::size_t kMaxMessageBytes{512};
// About 100 ms of telemetry; beyond that the server task is stalled and lines are dropped.
// A dropped fault event is not lost for good: the fault repeats after every mode line.
constexpr int kMaxPendingJobs{5};
// Seconds a send may block before the client counts as gone
constexpr int kSendTimeoutSeconds{1};
// Milliseconds a broadcast send to a WebSocket client may block. A phone that left without
// closing its socket stops reading; the server task must not wait a full second on it per line.
constexpr int kClientSendTimeoutMilliseconds{200};
// Strings and logging in the handlers need more than the default 4 KiB
constexpr std::size_t kServerStackBytes{6144};

httpd_ws_frame_t text_frame(const std::string& text) {
    httpd_ws_frame_t frame{};
    frame.final = true;
    frame.type = HTTPD_WS_TYPE_TEXT;
    frame.payload = reinterpret_cast<std::uint8_t*>(const_cast<char*>(text.data()));
    frame.len = text.size();
    return frame;
}

} // namespace

WebSocketServer::WebSocketServer(ConnectHandler on_connect, LineHandler on_line)
    : on_connect_{std::move(on_connect)}, on_line_{std::move(on_line)} {}

void WebSocketServer::start(std::uint16_t port, const char* path) {
    path_ = path;
    max_clients_ = kMaxClients;

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = port;
    config.max_open_sockets = kMaxClients;
    // A new client replaces the least recently used one instead of being refused
    config.lru_purge_enable = true;
    config.send_wait_timeout = kSendTimeoutSeconds;
    config.stack_size = kServerStackBytes;
    // A phone that vanished (Wi-Fi off) is found by TCP keep-alive and its socket closed
    config.keep_alive_enable = true;
    config.keep_alive_idle = 5;
    config.keep_alive_interval = 2;
    config.keep_alive_count = 3;
    // Keep the network on core 0; the control loop owns core 1
    config.core_id = 0;
    ESP_ERROR_CHECK(httpd_start(&handle_, &config));

    httpd_uri_t uri{};
    uri.uri = path_.c_str();
    uri.method = HTTP_GET;
    uri.handler = &WebSocketServer::handle_request;
    uri.user_ctx = this;
    uri.is_websocket = true;
#ifdef CONFIG_HTTPD_WS_POST_HANDSHAKE_CB_SUPPORT
    // ESP-IDF 6 answers the handshake itself and does not call the handler for it
    uri.ws_post_handshake_cb = &WebSocketServer::handle_handshake_done;
#endif
    ESP_ERROR_CHECK(httpd_register_uri_handler(handle_, &uri));

    ESP_LOGI(kLogTag, "Listening on port %u, path %s", static_cast<unsigned>(port), path_.c_str());
}

esp_err_t WebSocketServer::handle_handshake_done(httpd_req_t* request) {
    auto* self = static_cast<WebSocketServer*>(request->user_ctx);
    const int fd = httpd_req_to_sockfd(request);
    ESP_LOGI(kLogTag, "Client connected, fd=%d", fd);
    timeval send_timeout{};
    send_timeout.tv_sec = 0;
    send_timeout.tv_usec = kClientSendTimeoutMilliseconds * 1000;
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &send_timeout, sizeof(send_timeout));
    // The number may belong to a socket that was closed after a failed send
    std::erase(self->closing_fds_, fd);
    self->on_connect_();
    return ESP_OK;
}

esp_err_t WebSocketServer::handle_request(httpd_req_t* request) {
    // Older ESP-IDF versions call the handler with the handshake GET instead of a callback
    if (request->method == HTTP_GET) {
        return handle_handshake_done(request);
    }
    auto* self = static_cast<WebSocketServer*>(request->user_ctx);

    httpd_ws_frame_t frame{};
    // First call with length 0 reads only the frame header
    esp_err_t result = httpd_ws_recv_frame(request, &frame, 0);
    if (result != ESP_OK) {
        return result;
    }
    if (frame.len > kMaxMessageBytes) {
        ESP_LOGW(kLogTag, "Message of %u bytes refused", static_cast<unsigned>(frame.len));
        return ESP_FAIL;
    }
    std::string text(frame.len, '\0');
    if (frame.len > 0) {
        frame.payload = reinterpret_cast<std::uint8_t*>(text.data());
        result = httpd_ws_recv_frame(request, &frame, frame.len);
        if (result != ESP_OK) {
            return result;
        }
    }
    if (frame.type != HTTPD_WS_TYPE_TEXT) {
        return ESP_OK;
    }

    std::size_t start{0};
    while (start <= text.size()) {
        const std::size_t newline = text.find('\n', start);
        const std::size_t end = newline == std::string::npos ? text.size() : newline;
        ++self->received_line_count_;
        const std::string reply = self->on_line_(text.substr(start, end - start));
        if (!reply.empty()) {
            httpd_ws_frame_t reply_frame = text_frame(reply);
            result = httpd_ws_send_frame(request, &reply_frame);
            if (result != ESP_OK) {
                return result;
            }
        }
        if (newline == std::string::npos) {
            break;
        }
        start = newline + 1;
    }
    return ESP_OK;
}

void WebSocketServer::broadcast(std::vector<std::string> lines) {
    if (handle_ == nullptr || lines.empty()) {
        return;
    }
    if (pending_jobs_.load() >= kMaxPendingJobs) {
        return;
    }
    auto* job = new BroadcastJob{this, std::move(lines)};
    ++pending_jobs_;
    if (httpd_queue_work(handle_, &WebSocketServer::run_broadcast, job) != ESP_OK) {
        --pending_jobs_;
        delete job;
    }
}

void WebSocketServer::run_broadcast(void* argument) {
    std::unique_ptr<BroadcastJob> job{static_cast<BroadcastJob*>(argument)};
    WebSocketServer* self = job->server;

    int client_fds[kMaxClients];
    std::size_t client_count{kMaxClients};
    int websocket_count{0};
    if (httpd_get_client_list(self->handle_, &client_count, client_fds) == ESP_OK) {
        // Forget closing sockets that are gone
        std::erase_if(self->closing_fds_, [&](int closing_fd) {
            return std::find(client_fds, client_fds + client_count, closing_fd) == client_fds + client_count;
        });
        for (std::size_t index{0}; index < client_count; ++index) {
            const int fd = client_fds[index];
            if (httpd_ws_get_fd_info(self->handle_, fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
                continue;
            }
            // A send already failed; the close is queued behind this job
            if (std::find(self->closing_fds_.begin(), self->closing_fds_.end(), fd) != self->closing_fds_.end()) {
                continue;
            }
            ++websocket_count;
            for (const std::string& line : job->lines) {
                httpd_ws_frame_t frame = text_frame(line);
                if (httpd_ws_send_frame_async(self->handle_, fd, &frame) != ESP_OK) {
                    ESP_LOGW(kLogTag, "Send failed, closing fd=%d", fd);
                    self->closing_fds_.push_back(fd);
                    httpd_sess_trigger_close(self->handle_, fd);
                    break;
                }
            }
        }
    }
    self->client_count_ = websocket_count;
    --self->pending_jobs_;
}

} // namespace pendulum::firmware
