// Test-only hardware substitute. No MMIO, GPIO, SSH, or board access.
#include "hardware.hpp"
#include "iface.hpp"
#include "version.hpp"
#include <csignal>
#include <cstdlib>
#include <iostream>

unsigned SERVER_VERSION_UINT = 0x10007;
std::string SERVER_VERSION_STR = "1.0.7";
hardware* hw;
hardware::hardware() {}
hardware::~hardware() {}
emergency_stop_result hardware::emergency_stop(const std::string&, const std::string&) {
    return {true, true, true, true};
}

int hardware::run_request(server_action& action) {
    std::lock_guard<std::mutex> guard(_request_mutex);
    auto writer = action.get_writer();
    mpack_start_map(writer, 1);
    int present;
    action.get_command_and_start_reply("ping", present);
    if (present == 1) {
        mpack_write_cstr(writer, "pong");
    } else {
        auto run = action.get_command_and_start_reply("run_seq", present);
        int mode = mpack_node_int(mpack_node_map_cstr(run, "test"));
        if (mode == 1) action.add_error("injected hardware failure");
        if (mode == 2) throw std::logic_error("injected handler exception");
        if (mode == 3) {
            std::vector<uint32_t> data(65536, 0x12345678), empty;
            action.start_chunks(data.size());
            for (unsigned i = 0; i < 64; ++i) {
                action.send_intermediate_chunk(data, data, empty, empty, 0, data.size(), i);
                if (static_cast<stream_t*>(mpack_writer_context(writer))->io_failed) break;
            }
        }
        mpack_start_map(writer, 1);
        mpack_write_cstr(writer, "final");
        mpack_write_bool(writer, true);
        mpack_finish_map(writer);
    }
    mpack_finish_map(writer);
    return 0;
}

int main(int argc, char** argv) {
    // Python normally ignores SIGPIPE; explicitly exercise the server's default disposition.
    signal(SIGPIPE, SIG_DFL);
    std::string mode = argv[1];
    if (mode == "server") {
        hardware stub;
        hw = &stub;
        iface server(static_cast<unsigned>(atoi(argv[2])));
        std::cout << "READY" << std::endl;
        server.run_stream();
    } else if (mode == "write_closed") {
        int sockets[2];
        if (socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) != 0) return 2;
        stream_t stream{sockets[0], diagnostic_context{sockets[0], 77}};
        close(sockets[1]);
        char buffer[64];
        mpack_writer_t writer;
        mpack_writer_init(&writer, buffer, sizeof(buffer));
        mpack_writer_set_context(&writer, &stream);
        write_stream(&writer, "reply", 5);
        bool ok = mpack_writer_error(&writer) == mpack_error_io;
        mpack_writer_destroy(&writer);
        close(sockets[0]);
        return ok ? 0 : 3;
    } else {
        diagnostic_context context;
        std::string message(600, 'x');
        message[10] = '\n';
        int count = mode == "flood" ? 800 : 2000;
        for (int i = 0; i < count; ++i) {
            int error = mode == "flood" && i % 2 ? ECONNRESET : EPIPE;
            log_diagnostic(diagnostic_event::send, &context, error, message.c_str());
        }
        if (mode == "rate")
            log_diagnostic(diagnostic_event::send, &context, ECONNRESET, "changed errno");
    }
}
