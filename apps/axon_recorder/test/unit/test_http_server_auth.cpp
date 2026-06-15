// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#include <boost/asio.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <thread>
#include <vector>

#include "../../src/http/http_server.hpp"

namespace asio = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
using tcp = asio::ip::tcp;

using namespace axon::recorder;

namespace {

uint16_t find_free_port_pair() {
  for (uint16_t port = 19000; port < 25000; port += 2) {
    boost::system::error_code ec1;
    boost::system::error_code ec2;
    asio::io_context ioc;
    tcp::acceptor http_acceptor(ioc);
    tcp::acceptor ws_acceptor(ioc);
    http_acceptor.open(tcp::v4(), ec1);
    ws_acceptor.open(tcp::v4(), ec2);
    if (ec1 || ec2) {
      continue;
    }
    http_acceptor.set_option(asio::socket_base::reuse_address(true), ec1);
    ws_acceptor.set_option(asio::socket_base::reuse_address(true), ec2);
    http_acceptor.bind({asio::ip::make_address("127.0.0.1"), port}, ec1);
    ws_acceptor.bind({asio::ip::make_address("127.0.0.1"), static_cast<uint16_t>(port + 1)}, ec2);
    if (!ec1 && !ec2) {
      return port;
    }
  }
  throw std::runtime_error("failed to find free port pair");
}

RpcCallbacks make_callbacks() {
  RpcCallbacks callbacks;
  callbacks.get_state = [] {
    return "idle";
  };
  callbacks.get_stats = [] {
    return nlohmann::json{{"messages_received", 0}, {"messages_written", 0}};
  };
  callbacks.quit = [] {};
  return callbacks;
}

http::response<http::string_body> send_request(
  uint16_t port, http::verb method, const std::string& target,
  const std::vector<std::pair<std::string, std::string>>& headers = {}
) {
  asio::io_context ioc;
  tcp::resolver resolver(ioc);
  beast::tcp_stream stream(ioc);
  auto const results = resolver.resolve("127.0.0.1", std::to_string(port));
  stream.connect(results);

  http::request<http::string_body> request{method, target, 11};
  request.set(http::field::host, "127.0.0.1");
  request.set(http::field::user_agent, "test_http_server_auth");
  for (const auto& [name, value] : headers) {
    request.set(name, value);
  }
  request.prepare_payload();
  http::write(stream, request);

  beast::flat_buffer buffer;
  http::response<http::string_body> response;
  http::read(stream, buffer, response);
  beast::error_code ec;
  stream.socket().shutdown(tcp::socket::shutdown_both, ec);
  return response;
}

}  // namespace

TEST(HttpServerAuthTest, RpcEndpointsRequireConfiguredToken) {
  const uint16_t port = find_free_port_pair();
  HttpServer server("127.0.0.1", port, LocalRpcAuthConfig{"local-token"});
  server.register_callbacks(make_callbacks());

  ASSERT_TRUE(server.start()) << server.get_last_error();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  auto response = send_request(port, http::verb::get, "/health");
  EXPECT_EQ(response.result(), http::status::ok);

  response = send_request(port, http::verb::get, "/rpc/state");
  EXPECT_EQ(response.result(), http::status::unauthorized);
  EXPECT_NE(response.body().find("missing RPC credentials"), std::string::npos);

  response = send_request(port, http::verb::get, "/rpc/state", {{"Authorization", "Bearer wrong"}});
  EXPECT_EQ(response.result(), http::status::forbidden);
  EXPECT_NE(response.body().find("invalid RPC credentials"), std::string::npos);

  response =
    send_request(port, http::verb::get, "/rpc/state", {{"Authorization", "Bearer local-token"}});
  EXPECT_EQ(response.result(), http::status::ok);
  EXPECT_NE(response.body().find("\"success\":true"), std::string::npos);

  response = send_request(port, http::verb::get, "/rpc/state", {{"X-API-Key", "local-token"}});
  EXPECT_EQ(response.result(), http::status::ok);
  EXPECT_NE(response.body().find("\"success\":true"), std::string::npos);

  server.stop();
}

TEST(HttpServerAuthTest, StrictLocalHttpRejectsNonLoopbackCorsOrigins) {
  const uint16_t port = find_free_port_pair();
  HttpServer server("127.0.0.1", port, LocalRpcAuthConfig{}, true);
  server.register_callbacks(make_callbacks());

  ASSERT_TRUE(server.start()) << server.get_last_error();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  auto response =
    send_request(port, http::verb::get, "/health", {{"Origin", "http://evil.example"}});
  EXPECT_EQ(response.result(), http::status::forbidden);
  EXPECT_TRUE(std::string(response["Access-Control-Allow-Origin"]).empty());
  EXPECT_NE(response.body().find("strict local HTTP mode"), std::string::npos);

  response = send_request(port, http::verb::get, "/health", {{"Origin", "http://localhost:8082"}});
  EXPECT_EQ(response.result(), http::status::ok);
  EXPECT_EQ(std::string(response["Access-Control-Allow-Origin"]), "http://localhost:8082");
  EXPECT_NE(response.body().find("\"strict_local_http\":true"), std::string::npos);

  response =
    send_request(port, http::verb::get, "/rpc/state", {{"Origin", "http://127.0.0.1:8082"}});
  EXPECT_EQ(response.result(), http::status::ok);
  EXPECT_EQ(std::string(response["Access-Control-Allow-Origin"]), "http://127.0.0.1:8082");

  response =
    send_request(port, http::verb::options, "/rpc/state", {{"Origin", "http://evil.example"}});
  EXPECT_EQ(response.result(), http::status::forbidden);

  response = send_request(port, http::verb::get, "/health");
  EXPECT_EQ(response.result(), http::status::ok);
  EXPECT_TRUE(std::string(response["Access-Control-Allow-Origin"]).empty());

  server.stop();
}

TEST(HttpServerAuthTest, NonStrictLocalHttpReflectsCorsOriginForCompatibility) {
  const uint16_t port = find_free_port_pair();
  HttpServer server("127.0.0.1", port, LocalRpcAuthConfig{}, false);
  server.register_callbacks(make_callbacks());

  ASSERT_TRUE(server.start()) << server.get_last_error();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  auto response =
    send_request(port, http::verb::get, "/health", {{"Origin", "http://evil.example"}});
  EXPECT_EQ(response.result(), http::status::ok);
  EXPECT_EQ(std::string(response["Access-Control-Allow-Origin"]), "http://evil.example");
  EXPECT_NE(response.body().find("\"strict_local_http\":false"), std::string::npos);

  response = send_request(port, http::verb::get, "/health");
  EXPECT_EQ(response.result(), http::status::ok);
  EXPECT_EQ(std::string(response["Access-Control-Allow-Origin"]), "*");

  server.stop();
}
