// Who publishes on a DDS topic, learned from discovery alone (M12; CycloneDDS built-in topics). Nothing is subscribed or
// published, no message type is needed: the read-only observer uses it to see whether someone - the robot's own controller,
// a forgotten process - commands the motors on rt/lowcmd, and DdsRobotIO refuses to command while anyone else does.
#pragma once

#include <memory>
#include <string>
#include <vector>

namespace hc::hw {

struct Publisher {
  std::string id;           // the endpoint's GUID, hex
  std::string participant;  // its participant's GUID
  std::string type;         // type name on the wire
  std::string process;      // "name (pid) on host" as its participant announces itself; empty if it does not
  bool own = false;         // of this process: same host name and pid
};

class PublisherWatch {
 public:
  // Joins the same domain and interface as the rest of the process (joinDds).
  PublisherWatch(int domain, const std::string& interface);
  ~PublisherWatch();
  PublisherWatch(const PublisherWatch&) = delete;
  PublisherWatch& operator=(const PublisherWatch&) = delete;
  // The writers on `topic` known at this moment. Discovery takes a moment after start-up. Allocates: not for the control thread.
  std::vector<Publisher> publishers(const std::string& topic);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace hc::hw
