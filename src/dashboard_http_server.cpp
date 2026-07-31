#include "performance_dashboard.h"
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <fcntl.h>
#include <cstring>
#include <sstream>
#include <iomanip>

namespace {
bool ends_with(const std::string& str, const std::string& suffix) {
    if (suffix.size() > str.size()) return false;
    return str.compare(str.size() - suffix.size(), suffix.size(), suffix) == 0;
}
}

namespace ap {

// Simple HTTP server implementation for dashboard UI
void PerformanceDashboard::runHTTPServer() {
    DashboardResourceManager resources(config_.ui_root);

    // Create socket
    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) {
        ErrorManager::getInstance().reportError(
            ErrorCode::NETWORK_ERROR,
            ErrorSeverity::ERROR,
            Subsystem::MONITORING,
            ErrorCategory::COMMUNICATION,
            "Failed to create HTTP socket"
        );
        return;
    }

    // Allow socket reuse
    int opt = 1;
    if (setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt)) < 0) {
        close(server_fd);
        return;
    }

    // Bind socket
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = INADDR_ANY;
    address.sin_port = htons(config_.http_port);

    if (bind(server_fd, (struct sockaddr*)&address, sizeof(address)) < 0) {
        ErrorManager::getInstance().reportError(
            ErrorCode::NETWORK_ERROR,
            ErrorSeverity::ERROR,
            Subsystem::MONITORING,
            ErrorCategory::COMMUNICATION,
            "Failed to bind HTTP socket to port " + std::to_string(config_.http_port)
        );
        close(server_fd);
        return;
    }

    // Listen for connections
    if (listen(server_fd, 10) < 0) {
        close(server_fd);
        return;
    }

    // Set socket to non-blocking
    int flags = fcntl(server_fd, F_GETFL, 0);
    fcntl(server_fd, F_SETFL, flags | O_NONBLOCK);

    while (running_) {
        // Accept connections with timeout
        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(server_fd, &readfds);

        timeval timeout;
        timeout.tv_sec = 0;
        timeout.tv_usec = 100000; // 100ms

        int activity = select(server_fd + 1, &readfds, nullptr, nullptr, &timeout);

        if (activity < 0) {
            continue;
        }

        if (activity == 0) {
            continue; // Timeout, check if still running
        }

        // Accept connection
        sockaddr_in client_addr{};
        socklen_t client_len = sizeof(client_addr);
        int client_fd = accept(server_fd, (struct sockaddr*)&client_addr, &client_len);

        if (client_fd < 0) {
            continue;
        }

        // Handle request in separate thread to avoid blocking
        std::thread([this, client_fd, &resources]() {
            char buffer[4096] = {0};
            int bytes_read = recv(client_fd, buffer, sizeof(buffer) - 1, 0);

            if (bytes_read > 0) {
                // Parse HTTP request
                std::string request(buffer);
                std::string path = "/";

                // Extract path from GET request
                if (request.substr(0, 4) == "GET ") {
                    size_t path_start = 4;
                    size_t path_end = request.find(' ', path_start);
                    if (path_end != std::string::npos) {
                        path = request.substr(path_start, path_end - path_start);
                    }
                }

                // Get resource content
                std::string content = resources.getResource(path);
                std::string content_type = getMimeType(path);

                // Build HTTP response
                std::ostringstream response;
                if (!content.empty()) {
                    response << "HTTP/1.1 200 OK\r\n";
                    response << "Content-Type: " << content_type << "\r\n";
                    response << "Content-Length: " << content.length() << "\r\n";
                    response << "Access-Control-Allow-Origin: *\r\n";
                    response << "Cache-Control: no-cache\r\n";
                    response << "\r\n";
                    response << content;
                } else {
                    std::string not_found = "404 Not Found";
                    response << "HTTP/1.1 404 Not Found\r\n";
                    response << "Content-Type: text/plain\r\n";
                    response << "Content-Length: " << not_found.length() << "\r\n";
                    response << "\r\n";
                    response << not_found;
                }

                // Send response
                send(client_fd, response.str().c_str(), response.str().length(), 0);
            }

            close(client_fd);
        }).detach();
    }

    close(server_fd);
}

std::string PerformanceDashboard::getMimeType(const std::string& path) {
    if (ends_with(path, ".html") || path == "/") {
        return "text/html";
    } else if (ends_with(path, ".css")) {
        return "text/css";
    } else if (ends_with(path, ".js")) {
        return "application/javascript";
    } else if (ends_with(path, ".json")) {
        return "application/json";
    } else if (ends_with(path, ".png")) {
        return "image/png";
    } else if (ends_with(path, ".jpg") || ends_with(path, ".jpeg")) {
        return "image/jpeg";
    } else if (ends_with(path, ".svg")) {
        return "image/svg+xml";
    }
    return "text/plain";
}

} // namespace ap