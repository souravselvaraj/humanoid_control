#include "humanoid_hw/publisher_watch.hpp"

#include "humanoid_hw/low_state_observer.hpp"

#include <dds/dds.h>
#include <unistd.h>

#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace hc::hw {

namespace {
std::string hex(const dds_guid_t& g) {
  std::string s;
  for (unsigned char b : g.v) {
    s.push_back("0123456789abcdef"[b >> 4]);
    s.push_back("0123456789abcdef"[b & 15]);
  }
  return s;
}
std::string property(const dds_qos_t* qos, const char* name) {  // CycloneDDS puts these on every participant
  char* value = nullptr;
  std::string s;
  if (dds_qget_prop(qos, name, &value) && value != nullptr) s = value;
  dds_free(value);
  return s;
}
}  // namespace

struct PublisherWatch::Impl {
  dds_entity_t participant = 0, endpoints = 0, participants = 0;
};
PublisherWatch::PublisherWatch(int domain, const std::string& interface) : impl_(std::make_unique<Impl>()) {
  joinDds(domain, interface);  // the domain, with its interface, now exists in this process; a second participant shares it
  impl_->participant = dds_create_participant(static_cast<dds_domainid_t>(domain), nullptr, nullptr);
  if (impl_->participant < 0) throw std::runtime_error(std::string("PublisherWatch: ") + dds_strretcode(-impl_->participant));
  impl_->endpoints = dds_create_reader(impl_->participant, DDS_BUILTIN_TOPIC_DCPSPUBLICATION, nullptr, nullptr);
  impl_->participants = dds_create_reader(impl_->participant, DDS_BUILTIN_TOPIC_DCPSPARTICIPANT, nullptr, nullptr);
  for (dds_entity_t e : {impl_->endpoints, impl_->participants})
    if (e < 0) throw std::runtime_error(std::string("PublisherWatch: ") + dds_strretcode(-e));
}
PublisherWatch::~PublisherWatch() = default;  // DDS entities live as long as the process (see LowStateObserver's destructor)

std::vector<Publisher> PublisherWatch::publishers(const std::string& topic) {
  // read, not take: the readers keep the current endpoints and participants; those that left are no longer ALIVE
  constexpr std::uint32_t kMax = 2048;  // of every topic on the network, a robot's included
  constexpr std::uint32_t kCurrent = DDS_ANY_SAMPLE_STATE | DDS_ANY_VIEW_STATE | DDS_ALIVE_INSTANCE_STATE;
  std::vector<void*> samples(kMax, nullptr);
  std::vector<dds_sample_info_t> info(kMax);
  auto each = [&](dds_entity_t reader, auto&& use) {
    samples.assign(kMax, nullptr);
    const dds_return_t n = dds_read_mask(reader, samples.data(), info.data(), kMax, kMax, kCurrent);
    if (n < 0) throw std::runtime_error(std::string("PublisherWatch: ") + dds_strretcode(-n));
    for (int i = 0; i < n; ++i)
      if (info[static_cast<std::size_t>(i)].valid_data) use(samples[static_cast<std::size_t>(i)]);
    if (n > 0) dds_return_loan(reader, samples.data(), n);
  };
  std::vector<Publisher> out;
  each(impl_->endpoints, [&](const void* sample) {
    const auto& e = *static_cast<const dds_builtintopic_endpoint_t*>(sample);
    if (topic == e.topic_name) out.push_back({hex(e.key), hex(e.participant_key), e.type_name, "", false});
  });
  if (out.empty()) return out;
  char host[256] = "";
  gethostname(host, sizeof host - 1);
  each(impl_->participants, [&](const void* sample) {
    const auto& p = *static_cast<const dds_builtintopic_participant_t*>(sample);
    const std::string id = hex(p.key);
    for (Publisher& x : out) {
      if (x.participant != id || p.qos == nullptr) continue;
      const std::string pid = property(p.qos, "__Pid"), where = property(p.qos, "__Hostname");
      if (!pid.empty()) x.process = property(p.qos, "__ProcessName") + " (" + pid + ") on " + where;
      x.own = pid == std::to_string(getpid()) && where == host;
    }
  });
  return out;
}

}  // namespace hc::hw
