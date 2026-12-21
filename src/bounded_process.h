#ifndef ODOM_TO_MAVROS_BOUNDED_PROCESS_H
#define ODOM_TO_MAVROS_BOUNDED_PROCESS_H

#include <cerrno>
#include <csignal>
#include <spawn.h>
#include <string>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

extern char** environ;

// Private socket protocol: R = ready, L = request LAND, S = service succeeded.
// Only one child can own a request. Reap it before starting a replacement.
class BoundedProcess
{
public:
  enum class Result { Idle, Running, Ready, Success, Failed, TimedOut };
  BoundedProcess() = default;
  BoundedProcess(const BoundedProcess&) = delete;
  BoundedProcess& operator=(const BoundedProcess&) = delete;
  ~BoundedProcess()
  {
    closeControl();
    if (pid_ <= 0) return;
    ::kill(pid_, SIGKILL);
    int status;
    while (::waitpid(pid_, &status, 0) < 0 && errno == EINTR) {}
  }

  bool running() const { return pid_ > 0; }
  bool ready() const { return running() && phase_ == Phase::Ready; }

  int start(const std::string& executable, std::vector<std::string> args,
            double now, double timeout)
  {
    if (running()) return EBUSY;
    args.insert(args.begin(), executable);
    std::vector<char*> argv;
    argv.reserve(args.size() + 1);
    for (auto& arg : args) argv.push_back(&arg[0]);
    argv.push_back(nullptr);

    // Both original descriptors close on exec. Only the stdin duplicate survives.
    int sockets[2];
    if (::socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, sockets) != 0) return errno;
    posix_spawn_file_actions_t actions;
    pid_t child = -1;
    int error = ::posix_spawn_file_actions_init(&actions);
    if (!error) {
      error = ::posix_spawn_file_actions_adddup2(&actions, sockets[1], STDIN_FILENO);
      if (!error)
        error = ::posix_spawn(&child, executable.c_str(), &actions, nullptr, argv.data(), environ);
      ::posix_spawn_file_actions_destroy(&actions);
    }
    ::close(sockets[1]);
    if (error) {
      ::close(sockets[0]);
      return error;
    }
    pid_ = child;
    control_ = sockets[0];
    phase_ = Phase::Starting;
    deadline_ = now + timeout;
    timed_out_ = false;
    return 0;
  }

  int send(double now, double timeout)
  {
    if (!ready()) return EINVAL;
    if (::send(control_, "L", 1, MSG_NOSIGNAL | MSG_DONTWAIT) != 1) return errno;
    phase_ = Phase::Calling;
    deadline_ = now + timeout;
    return 0;
  }

  Result poll(double now)
  {
    if (!running()) return Result::Idle;
    int status = 0;
    const pid_t reaped = ::waitpid(pid_, &status, WNOHANG);
    if (reaped < 0 && errno != ECHILD) return Result::Running;
    if (reaped != 0) {
      // A successful response can precede a stalled ROS shutdown and SIGKILL.
      const bool called = phase_ == Phase::Calling;
      const bool receipt = called && receive() == 'S';
      pid_ = -1;
      closeControl();
      if (receipt) return Result::Success;
      if (timed_out_) return Result::TimedOut;
      return called && reaped > 0 && WIFEXITED(status) && WEXITSTATUS(status) == 0
          ? Result::Success : Result::Failed;
    }

    if (timed_out_) return Result::Running;
    if (phase_ == Phase::Starting) {
      const int message = receive();
      if (message == 'R') phase_ = Phase::Ready;
      else if (message != -1) ::kill(pid_, SIGKILL);
    }
    if (ready()) return Result::Ready;
    if (now >= deadline_) {
      ::kill(pid_, SIGKILL);
      timed_out_ = true;
    }
    return Result::Running;
  }

private:
  // -1 means no byte available yet; EOF or protocol failure is terminal.
  int receive() const
  {
    unsigned char byte;
    ssize_t n;
    do {
      n = ::recv(control_, &byte, 1, MSG_DONTWAIT);
    } while (n < 0 && errno == EINTR);
    if (n == 1) return byte;
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return -1;
    return 0;
  }

  void closeControl()
  {
    if (control_ >= 0) ::close(control_);
    control_ = -1;
  }

  enum class Phase { Starting, Ready, Calling };
  pid_t pid_ = -1;
  int control_ = -1;
  Phase phase_ = Phase::Starting;
  double deadline_ = 0.0;
  bool timed_out_ = false;
};
#endif
