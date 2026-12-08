#include "mpack/mpack.h"
#include "version.hpp"
#include "iface.hpp"
#include "hardware.hpp"
#include <sstream>
#include <iostream>
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <exception>
#include <cstring>
#include <algorithm>
#include <limits>
#include <poll.h>

extern hardware *hw;

namespace {
std::atomic<uint64_t> connection_count{0};

void copy_node_text(char* target, size_t capacity, mpack_node_t node) {
	if (mpack_node_type(node) != mpack_type_str) return;
	size_t length = std::min(capacity - 1, mpack_node_strlen(node));
	memcpy(target, mpack_node_str(node), length);
	target[length] = '\0';
}
}

std::string version_str(unsigned ver) {
	std::stringstream v;
	v << ((ver & 0xff0000) >> 16) << "." << ((ver & 0xff00) >> 8) << "." << (ver & 0xff);
	return v.str();
}

size_t read_stream(mpack_tree_t* tree, char* buffer, size_t count) {
	stream_t* stream = (stream_t *)mpack_tree_context(tree);
	ssize_t step;
	do { step = read(stream->fd, buffer, count); } while (step < 0 && errno == EINTR);
	if (step <= 0) {
		int error = step < 0 ? errno : 0;
		// A FIN between complete requests is normal (including connection probes).
		// data_length also covers a partial next request buffered by MPack read-ahead.
		if (error || tree->data_length)
			log_diagnostic(diagnostic_event::receive, &stream->diagnostic, error,
			               error ? "socket read failed" : "peer closed during an incomplete request");
		mpack_tree_flag_error(tree, mpack_error_io);
		return 0;
	}
	stream->diagnostic.received += static_cast<size_t>(step);
	return static_cast<size_t>(step);
}

void write_stream(mpack_writer_t* writer, const char* buffer, size_t count) {
	stream_t* stream = (stream_t *)mpack_writer_context(writer);
	if (stream->io_failed) {
		mpack_writer_flag_error(writer, mpack_error_io);
		return;
	}
	size_t written = 0;
	auto progress = std::chrono::steady_clock::now();
	while (written < count) {
		// Keep SIGPIPE local to this failed send instead of losing the whole server.
		// Nonblocking sends let us diagnose a stuck receiver without imposing a scan timeout.
		ssize_t amount = send(stream->fd, buffer + written, count - written, MSG_NOSIGNAL | MSG_DONTWAIT);
		if (amount < 0 && errno == EINTR) continue;
		if (amount < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
			pollfd wait{stream->fd, POLLOUT, 0};
			int ready = poll(&wait, 1, 1000);
			if (ready >= 0 || errno == EINTR) {
				if (std::chrono::steady_clock::now() - progress >= std::chrono::seconds(10))
					log_diagnostic(diagnostic_event::send_stalled, &stream->diagnostic, EAGAIN,
					               "reply send made no progress for at least 10s; still waiting for peer");
				continue;
			}
		}
		if (amount <= 0) {
			int error = amount < 0 ? errno : EPIPE;
			log_diagnostic(diagnostic_event::send, &stream->diagnostic, error, "socket reply send failed");
			stream->io_failed = true;
			mpack_writer_flag_error(writer, mpack_error_io);
			return;
		}
		written += (size_t)amount;
		stream->diagnostic.sent += static_cast<size_t>(amount);
		progress = std::chrono::steady_clock::now();
	}
}

server_action::server_action(mpack_node_t request_root, mpack_writer_t* writer):
// server_action::server_action(mpack_node_t request_root, char *reply_buffer):
//	_reply_buffer(reply_buffer)
	_wr(writer)
{
	auto r = request_root;
	_request_type = mpack_node_uint(mpack_node_array_at(r, 0));
	_reply_index = mpack_node_uint(mpack_node_array_at(r, 1));
	_request_version = mpack_node_uint(mpack_node_array_at(r, 3));

	_rd = mpack_node_array_at(r, 4);
	auto& diagnostic = static_cast<stream_t*>(mpack_writer_context(_wr))->diagnostic;
	diagnostic.packet = _reply_index;
	diagnostic.type = _request_type;
	if (_request_type == marcos_emergency_stop) strcpy(diagnostic.command, "emergency_stop");
	else if (_request_type == marcos_close_server) strcpy(diagnostic.command, "close_server");
	else if (mpack_node_type(_rd) == mpack_type_map && mpack_node_map_count(_rd))
		copy_node_text(diagnostic.command, sizeof(diagnostic.command), mpack_node_map_key_at(_rd, 0));
	if (mpack_node_type(_rd) == mpack_type_map) {
		auto parameters = _rd;
		if (_request_type == marcos_request)
			parameters = mpack_node_map_cstr_optional(_rd, "run_seq");
		if (mpack_node_type(parameters) == mpack_type_map)
			copy_node_text(diagnostic.acquisition, sizeof(diagnostic.acquisition),
			               mpack_node_map_cstr_optional(parameters, "acquisition_id"));
	}
	check_version();

	// Start constructing the reply
	mpack_start_array(_wr, 6);

	mpack_write_u32(_wr, marcos_reply);

	mpack_write_u32(_wr, _reply_index + 1); // reply index for the client to keep track
	mpack_write_u32(_wr, 0); // unused for now
	mpack_write_u32(_wr, SERVER_VERSION_UINT); // protocol version
}

server_action::~server_action() {
	end_chunks();
	// if (mpack_tree_destroy(&_tree) != mpack_ok) {
	// 	perror("Error occurred tearing down the reply MPack tree\n");
	// 	// throw std::runtime_error("Error occurred tearing down an MPack tree"); // SHOULD NOT THROW EXCEPTIONS IN DESTRUCTORS
	// }
}

size_t server_action::command_count() {
	return mpack_node_map_count(_rd);
}

mpack_node_t server_action::get_command_and_start_reply(const char* cstr, int &status) {
	mpack_node_t node = mpack_node_map_cstr_optional(_rd, cstr);
	if (mpack_node_is_missing(node)) status = 0;
	else if (mpack_node_is_nil(node)) status = -1;
	else {
		auto& diagnostic = static_cast<stream_t*>(mpack_writer_context(_wr))->diagnostic;
		snprintf(diagnostic.command, sizeof(diagnostic.command), "%s", cstr);
		// write the string into the reply node; next write
		// will presumably be the reply from the hardware
		// object
		mpack_write_cstr(_wr, cstr);
		status = 1;
	}
	return node;
}

int server_action::process_request() {
	if (_request_type != marcos_request) {
		if (_request_type == marcos_emergency_stop) {
			// Emergency stop deliberately bypasses the ordinary request mutex and
			// may therefore interrupt a run_seq being handled on another socket.
			std::string gradient_board_name;
			std::string acquisition_id;
			if (mpack_node_type(_rd) == mpack_type_map) {
				mpack_node_t grad_node = mpack_node_map_cstr_optional(_rd, "grad_board");
				if (!mpack_node_is_missing(grad_node) && mpack_node_type(grad_node) == mpack_type_str) {
					gradient_board_name.assign(mpack_node_str(grad_node), mpack_node_strlen(grad_node));
				}
				mpack_node_t id_node = mpack_node_map_cstr_optional(_rd, "acquisition_id");
				if (!mpack_node_is_missing(id_node) && mpack_node_type(id_node) == mpack_type_str) {
					acquisition_id.assign(mpack_node_str(id_node), mpack_node_strlen(id_node));
				}
			}
			emergency_stop_result result = hw->emergency_stop(gradient_board_name, acquisition_id);
			mpack_start_map(_wr, 1);
			mpack_write_cstr(_wr, "emergency_stop");
			mpack_start_map(_wr, 6);
			mpack_write_cstr(_wr, "ok");
			mpack_write(_wr, result.ok());
			mpack_write_cstr(_wr, "latched");
			mpack_write(_wr, true);
			mpack_write_cstr(_wr, "fsm_idle");
			mpack_write(_wr, result.fsm_idle);
			mpack_write_cstr(_wr, "digital_outputs_zeroed");
			mpack_write(_wr, result.digital_outputs_zeroed);
			mpack_write_cstr(_wr, "gradients_zeroed");
			mpack_write(_wr, result.gradients_zeroed);
			mpack_write_cstr(_wr, "rx_fifo_empty");
			mpack_write(_wr, result.rx_fifo_empty);
			mpack_finish_map(_wr);
			mpack_finish_map(_wr);
			if (result.ok()) add_info("Emergency stop latched; hardware is in the safe state.");
			else add_error("Emergency stop latched, but one or more hardware safety checks failed.");
			return 0;
		} else if (_request_type == marcos_close_server) {
			mpack_start_map(_wr, 0);
			mpack_finish_map(_wr);
			add_info("Shutting down server.");
			return -1; // message to iface to shut down server (maybe more in the future)
		}

		mpack_start_map(_wr, 0);
		mpack_finish_map(_wr);
		add_error("Unknown request packet type.");
		return 0;
	}
	// default: run the request on the hardware, feeding in this server_action object
	try {
		hw->run_request(*this);
	} catch (std::runtime_error &e) {
		add_error(e.what());
	}

	return 0;
}

ssize_t server_action::finish_reply() {
	encode_messages();
	// Do other stuff potentially in the future if the protocol expands, like status updates etc
	mpack_finish_array(_wr);
	return 0;
}

void server_action::send_reply() {
	mpack_writer_flush_message(_wr);
}

void server_action::start_chunks(size_t chunk_size) {
	if (_chunk_active) return;
	// Size the buffer generously for one chunk: 4 arrays * up to 8 bytes per entry + overhead.
	if (chunk_size > (std::numeric_limits<size_t>::max() - 4096) / 32)
		throw std::length_error("RX chunk buffer size overflow");
	_chunk_buf_size = chunk_size * 4 * 8 + 4096;
	_chunk_buf = (char *)malloc(_chunk_buf_size);
	if (!_chunk_buf) throw std::bad_alloc();
	mpack_writer_init(&_chunk_wr, _chunk_buf, _chunk_buf_size);
	mpack_writer_set_context(&_chunk_wr, mpack_writer_context(_wr));
	mpack_writer_set_flush(&_chunk_wr, &write_stream);
	_chunk_active = true;
}

void server_action::send_intermediate_chunk(const std::vector<uint32_t> &rx0_i, const std::vector<uint32_t> &rx0_q,
                                           const std::vector<uint32_t> &rx1_i, const std::vector<uint32_t> &rx1_q,
                                           size_t start, size_t count, size_t chunk_index) {
	mpack_writer_t *w = &_chunk_wr;
	bool has_rx0 = (rx0_i.size() >= start + count);
	bool has_rx1 = (rx1_i.size() >= start + count);

	mpack_start_array(w, 6);
	mpack_write_u32(w, marcos_reply);
	mpack_write_u32(w, _reply_index + 1);
	mpack_write_u32(w, 0);
	mpack_write_u32(w, SERVER_VERSION_UINT);

	mpack_start_map(w, 1);
	mpack_write_cstr(w, "run_seq");
	mpack_start_map(w, (has_rx0 ? 2 : 0) + (has_rx1 ? 2 : 0) + 2);

	if (has_rx0) {
		mpack_write_cstr(w, "rx0_i");
		mpack_start_array(w, count);
		for (size_t k = 0; k < count; ++k) mpack_write_int(w, rx0_i[start + k]);
		mpack_finish_array(w);
		mpack_write_cstr(w, "rx0_q");
		mpack_start_array(w, count);
		for (size_t k = 0; k < count; ++k) mpack_write_int(w, rx0_q[start + k]);
		mpack_finish_array(w);
	}

	if (has_rx1) {
		mpack_write_cstr(w, "rx1_i");
		mpack_start_array(w, count);
		for (size_t k = 0; k < count; ++k) mpack_write_int(w, rx1_i[start + k]);
		mpack_finish_array(w);
		mpack_write_cstr(w, "rx1_q");
		mpack_start_array(w, count);
		for (size_t k = 0; k < count; ++k) mpack_write_int(w, rx1_q[start + k]);
		mpack_finish_array(w);
	}

	mpack_write_cstr(w, "chunk_index");
	mpack_write(w, (uint32_t)chunk_index);
	mpack_write_cstr(w, "final");
	mpack_write(w, false);

	mpack_finish_map(w); // run_seq map
	mpack_finish_map(w); // command map
	mpack_start_map(w, 0); // messages
	mpack_finish_map(w);
	mpack_finish_array(w);

	mpack_writer_flush_message(w);
}

void server_action::send_intermediate_armed() {
	if (!_chunk_active) start_chunks(0);
	mpack_writer_t *w = &_chunk_wr;

	mpack_start_array(w, 6);
	mpack_write_u32(w, marcos_reply);
	mpack_write_u32(w, _reply_index + 1);
	mpack_write_u32(w, 0);
	mpack_write_u32(w, SERVER_VERSION_UINT);
	mpack_start_map(w, 1);
	mpack_write_cstr(w, "run_seq");
	mpack_start_map(w, 2);
	mpack_write_cstr(w, "armed");
	mpack_write(w, true);
	mpack_write_cstr(w, "final");
	mpack_write(w, false);
	mpack_finish_map(w);
	mpack_finish_map(w);
	mpack_start_map(w, 0);
	mpack_finish_map(w);
	mpack_finish_array(w);
	mpack_writer_flush_message(w);
}

void server_action::end_chunks() {
	if (!_chunk_active) return;
	mpack_writer_destroy(&_chunk_wr);
	free(_chunk_buf);
	_chunk_buf = nullptr;
	_chunk_buf_size = 0;
	_chunk_active = false;
}

bool server_action::reader_err() {
	assert(false && "Not yet implemented");
	return false;
}

void server_action::encode_messages() {
	// Assumes that we're on the final element of the MaRCoS reply
	bool send_errors = _errors.size(), send_warnings = _warnings.size(), send_infos = _infos.size(); // nonzero = true
	int map_size = send_errors + send_warnings + send_infos; // how many nonzero
	mpack_start_map(_wr, map_size);

	// Should use a generic function, but too lazy
	if (send_errors) {
		mpack_write_cstr(_wr, "errors");
		mpack_start_array(_wr, _errors.size());
		for (auto &k: _errors) mpack_write_cstr(_wr, k.c_str());
		mpack_finish_array(_wr);
	}

	if (send_warnings) {
		mpack_write_cstr(_wr, "warnings");
		mpack_start_array(_wr, _warnings.size());
		for (auto &k: _warnings) mpack_write_cstr(_wr, k.c_str());
		mpack_finish_array(_wr);
	}

	if (send_infos) {
		mpack_write_cstr(_wr, "infos");
		mpack_start_array(_wr, _infos.size());
		for (auto &k: _infos) mpack_write_cstr(_wr, k.c_str());
		mpack_finish_array(_wr);
	}
	mpack_finish_map(_wr);
}

void server_action::add_error(std::string s) {
	log_diagnostic(diagnostic_event::request_error,
	               &static_cast<stream_t*>(mpack_writer_context(_wr))->diagnostic, 0, s.c_str());
	_errors.push_back(s);
}
void server_action::add_warning(std::string s) {
	log_diagnostic(diagnostic_event::request_warning,
	               &static_cast<stream_t*>(mpack_writer_context(_wr))->diagnostic, 0, s.c_str());
	_warnings.push_back(s);
}
void server_action::add_info(std::string s) { _infos.push_back(s); }

void server_action::check_version() {
	char client_version_major = (_request_version & 0xff0000) >> 16;
	char client_version_minor = (_request_version & 0xff00) >> 8;
	char client_version_debug = _request_version & 0xff;

	std::stringstream e;

	if (client_version_major != VERSION_MAJOR) { // major version mismatch
		e << "Client version " << version_str(_request_version) << " significantly different from server version " << SERVER_VERSION_STR;
		add_error(e.str());
		// throw std::runtime_error(e.str());
	} else if (client_version_minor != VERSION_MINOR) {
		e << "Client version " << version_str(_request_version) << " different from server version " << SERVER_VERSION_STR;
		add_warning(e.str());
	} else if (client_version_debug != VERSION_DEBUG) {
		e << "Client version " << version_str(_request_version) << " differs slightly from server version " << SERVER_VERSION_STR;
		add_info(e.str());
	}
}

iface::iface(unsigned port) {
	init(port);
}

void iface::init(unsigned port) {
	if ( (_server_fd = socket(AF_INET, SOCK_STREAM, 0) ) < 0) {
		log_diagnostic(diagnostic_event::startup, nullptr, errno, "socket failed");
		perror("socket failed");
		exit(EXIT_FAILURE);
	}

	int reuseaddr = 1; // whether to reuse the address
	if (setsockopt(_server_fd, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT,
	               (void *)&reuseaddr , sizeof(reuseaddr)) ) {
		log_diagnostic(diagnostic_event::startup, nullptr, errno, "setsockopt failed");
		perror("setsockopt failed");
		exit(EXIT_FAILURE);
	}

	_address.sin_family = AF_INET;
	_address.sin_addr.s_addr = INADDR_ANY;
	_address.sin_port = htons(port);
	_addrlen = sizeof(_address);

	if (bind(_server_fd, (struct sockaddr *)&_address, _addrlen) < 0) {
		log_diagnostic(diagnostic_event::startup, nullptr, errno, "bind failed");
		perror("bind failed");
		exit(EXIT_FAILURE);
	}

	if ( listen(_server_fd, 10) ) {
		log_diagnostic(diagnostic_event::startup, nullptr, errno, "listen failed");
		perror("listen failed");
		exit(EXIT_FAILURE);
	}
}

void iface::run_stream() {
	while (_run_iface.load()) {
		sockaddr_in peer{};
		socklen_t peer_size = sizeof(peer);
		int connection_fd = accept(_server_fd, reinterpret_cast<sockaddr*>(&peer), &peer_size);
		if (connection_fd < 0) {
			if (!_run_iface.load()) break;
			if (errno == EINTR) continue;
			log_diagnostic(diagnostic_event::accept, nullptr, errno, "socket accept failed");
			continue;
		}
		uint64_t connection_id = ++connection_count;
		diagnostic_context diagnostic{connection_fd, connection_id};
		char ip[INET_ADDRSTRLEN];
		if (inet_ntop(AF_INET, &peer.sin_addr, ip, sizeof(ip)))
			snprintf(diagnostic.peer, sizeof(diagnostic.peer), "%s:%u", ip, ntohs(peer.sin_port));
		// Workers may have finished while accept() was waiting. Reclaim their
		// stacks before allocating another one; never wait for an active scan.
		reap_connection_threads();
		try {
			// Allocate the record before starting a thread. Otherwise an allocation
			// failure could destroy a temporary joinable thread and terminate us.
			_connection_threads.emplace_back();
			connection_worker &worker = _connection_threads.back();
			try {
				{
					std::lock_guard<std::mutex> guard(_connections_mutex);
					_connection_fds.insert(connection_fd);
				}
				// Keep this asynchronous so a separate emergency-stop connection
				// can interrupt a blocked run_seq. Keep workers joinable for shutdown.
				worker.thread = std::thread([this, diagnostic, &worker]() {
					handle_connection(diagnostic);
					worker.finished.store(true, std::memory_order_release);
				});
			} catch (...) {
				// Registration or thread construction failed; no worker was started.
				_connection_threads.pop_back();
				throw;
			}
		} catch (const std::exception &error) {
			auto system_error = dynamic_cast<const std::system_error*>(&error);
			int code = system_error ? system_error->code().value() :
			           (dynamic_cast<const std::bad_alloc*>(&error) ? ENOMEM : 0);
			log_diagnostic(diagnostic_event::worker, &diagnostic, code, error.what());
			connection_finished(connection_fd);
			close(connection_fd);
		}
	}

	stop_other_connections(-1);
	reap_connection_threads(true);
}

void iface::reap_connection_threads(bool join_all) {
	// Only the accept loop owns this list. Workers only set their own flag,
	// after handle_connection has closed the socket and released its buffers.
	// Do not hold _connections_mutex across join(): cleanup also needs it.
	for (auto worker = _connection_threads.begin(); worker != _connection_threads.end();) {
		if (!join_all && !worker->finished.load(std::memory_order_acquire)) {
			++worker;
			continue;
		}
		try {
			if (worker->thread.joinable()) worker->thread.join();
		} catch (const std::system_error& error) {
			log_diagnostic(diagnostic_event::worker, nullptr, error.code().value(), error.what());
			throw; // Preserve the existing failure behavior, but retain its cause.
		}
		worker = _connection_threads.erase(worker);
	}
}

void iface::handle_connection(diagnostic_context diagnostic) {
	const unsigned max_request_size = 1024*1024*320;
	const unsigned max_nodes = 8192;
	int connection_fd = diagnostic.fd;
	stream_t stream{connection_fd, diagnostic};
	char *reply_buf = (char *)malloc(64*1024);
	if (!reply_buf) {
		log_diagnostic(diagnostic_event::allocation, &stream.diagnostic, ENOMEM, "64 KiB reply buffer allocation failed");
		connection_finished(connection_fd);
		close(connection_fd);
		return;
	}

	mpack_tree_t tree;
	mpack_tree_init_stream(&tree, &read_stream, &stream, max_request_size, max_nodes);
	mpack_writer_t writer;
	mpack_writer_init(&writer, reply_buf, 64*1024);
	mpack_writer_set_context(&writer, &stream);
	mpack_writer_set_flush(&writer, &write_stream);

	bool shutdown_requested = false;
	while (_run_iface.load()) {
		++stream.diagnostic.request;
		stream.diagnostic.started = std::chrono::steady_clock::now();
		stream.diagnostic.packet = stream.diagnostic.type = 0;
		strcpy(stream.diagnostic.command, "-");
		strcpy(stream.diagnostic.acquisition, "-");
		mpack_tree_parse(&tree);
		mpack_error_t err = mpack_tree_error(&tree);
		if (err != mpack_ok) {
			if (err != mpack_error_io) {
				log_diagnostic(diagnostic_event::parse, &stream.diagnostic,
				               err == mpack_error_memory ? ENOMEM : 0, mpack_error_to_string(err));
			}
			break;
		}

		try {
			server_action sa(mpack_tree_root(&tree), &writer);
			int sa_status = sa.process_request();
			sa.finish_reply();
			sa.send_reply();
			if (sa_status != 0) {
				shutdown_requested = true;
				break;
			}
			if (stream.io_failed || mpack_writer_error(&writer) != mpack_ok) {
				if (!stream.io_failed)
					log_diagnostic(diagnostic_event::writer, &stream.diagnostic, 0,
					               mpack_error_to_string(mpack_writer_error(&writer)));
				break;
			}
		} catch (const std::bad_alloc& error) {
			log_diagnostic(diagnostic_event::allocation, &stream.diagnostic, ENOMEM, error.what());
			break;
		} catch (const std::exception& error) {
			log_diagnostic(diagnostic_event::exception, &stream.diagnostic, 0, error.what());
			break;
		} catch (...) {
			log_diagnostic(diagnostic_event::exception, &stream.diagnostic, 0, "unknown request exception");
			break;
		}
	}

	if (shutdown_requested) {
		_run_iface.store(false);
		hw->emergency_stop();
		shutdown(_server_fd, SHUT_RDWR);
		stop_other_connections(connection_fd);
	}

	mpack_error_t err = mpack_tree_destroy(&tree);
	if (err != mpack_ok && err != mpack_error_io) {
		log_diagnostic(diagnostic_event::parse, &stream.diagnostic, 0, mpack_error_to_string(err));
	}
	mpack_error_t writer_err = mpack_writer_destroy(&writer);
	if (writer_err != mpack_ok && writer_err != mpack_error_io) {
		log_diagnostic(diagnostic_event::writer, &stream.diagnostic, 0, mpack_error_to_string(writer_err));
	}

	connection_finished(connection_fd);
	close(connection_fd);
	free(reply_buf);
}

void iface::connection_finished(int connection_fd) {
	std::lock_guard<std::mutex> guard(_connections_mutex);
	_connection_fds.erase(connection_fd);
}

void iface::stop_other_connections(int except_fd) {
	std::lock_guard<std::mutex> guard(_connections_mutex);
	for (int fd : _connection_fds) {
		if (fd != except_fd) shutdown(fd, SHUT_RDWR);
	}
}

iface::~iface() {
	if (_server_fd >= 0) close(_server_fd);
}
