// ============================================================================
// FpgaPlTransport.hpp
//
// Custom Fast DDS TransportInterface for the PYNQ-Z2 FPGA PL RMII data plane.
//
// Why this exists:
// - The FPGA PL RMII IP owns its own IP/MAC (e.g., 192.168.2.201:7511), which
//   is not bound as a Linux network interface on the PS (eth0).
// - Standard UDPv4Transport cannot OpenInputChannel() on <pl_ip>:7511 because
//   Linux bind() fails on an IP not assigned to eth0.
// - Registering FpgaPlTransport alongside UDPv4Transport (for SPDP/SEDP on PS)
//   lets Fast DDS natively accept <pl_ip>:7511 in DataReaderQos::endpoint()
//   unicast_locator_list, advertise it in SEDP, and keep discovery on eth0—
//   with zero custom transport hacks on remote DDS nodes.
// ============================================================================

#ifndef _FPGA_PL_TRANSPORT_HPP_
#define _FPGA_PL_TRANSPORT_HPP_

#include <atomic>
#include <cstdint>
#include <cstring>
#include <fastdds/rtps/common/Locator.hpp>
#include <fastdds/rtps/common/LocatorList.hpp>
#include <fastdds/rtps/common/LocatorSelector.hpp>
#include <fastdds/rtps/transport/TransportDescriptorInterface.hpp>
#include <fastdds/rtps/transport/TransportInterface.hpp>

namespace fastdds_fpga {

    struct FpgaPlTransportDescriptor
        : public eprosima::fastdds::rtps::TransportDescriptorInterface {
        uint32_t pl_ip{0};
        uint16_t pl_rx_port{7511};

        FpgaPlTransportDescriptor(uint32_t ip = 0, uint16_t rx_port = 7511,
                                  uint32_t max_msg_size = 1468)
            : TransportDescriptorInterface(
                  max_msg_size,
                  eprosima::fastdds::rtps::s_maximumInitialPeersRange),
              pl_ip(ip),
              pl_rx_port(rx_port) {}

        eprosima::fastdds::rtps::TransportInterface* create_transport()
            const override;

        uint32_t min_send_buffer_size() const override {
            return maxMessageSize;
        }

        bool operator==(const FpgaPlTransportDescriptor& t) const {
            return TransportDescriptorInterface::operator==(t) &&
                   pl_ip == t.pl_ip && pl_rx_port == t.pl_rx_port;
        }
    };

    class FpgaPlTransport : public eprosima::fastdds::rtps::TransportInterface {
       public:
        using Locator = eprosima::fastdds::rtps::Locator;
        using LocatorList = eprosima::fastdds::rtps::LocatorList;
        using LocatorSelector = eprosima::fastdds::rtps::LocatorSelector;
        using PortParameters = eprosima::fastdds::rtps::PortParameters;
        using PropertyPolicy = eprosima::fastdds::rtps::PropertyPolicy;
        using SendResourceList = eprosima::fastdds::rtps::SendResourceList;
        using TransportDescriptorInterface =
            eprosima::fastdds::rtps::TransportDescriptorInterface;
        using TransportReceiverInterface =
            eprosima::fastdds::rtps::TransportReceiverInterface;

        explicit FpgaPlTransport(const FpgaPlTransportDescriptor& desc)
            : TransportInterface(LOCATOR_KIND_UDPv4), desc_(desc) {}

        bool init(const PropertyPolicy* = nullptr,
                  const uint32_t& = 0) override {
            return desc_.pl_ip != 0 && desc_.pl_rx_port != 0;
        }

        bool IsInputChannelOpen(const Locator& loc) const override {
            return input_open_.load() && matches_pl_locator(loc);
        }

        bool IsLocatorSupported(const Locator& loc) const override {
            return loc.kind == LOCATOR_KIND_UDPv4;
        }

        bool is_locator_allowed(const Locator& loc) const override {
            return matches_pl_locator(loc);
        }

        bool is_locator_reachable(
            const eprosima::fastdds::rtps::Locator_t&) override {
            // Outgoing RTPS discovery/software frames must use UDPv4Transport
            // on PS eth0; user-data TX is offloaded to the FPGA hardware via
            // /dev/axi_dma_dev.
            return false;
        }

        Locator RemoteToMainLocal(const Locator&) const override {
            Locator invalid;
            invalid.kind = LOCATOR_KIND_INVALID;
            return invalid;
        }

        bool OpenOutputChannel(SendResourceList&, const Locator&) override {
            return false;
        }

        bool OpenInputChannel(const Locator& loc, TransportReceiverInterface*,
                              uint32_t) override {
            if (!matches_pl_locator(loc)) {
                return false;
            }
            input_open_.store(true);
            return true;
        }

        bool CloseInputChannel(const Locator& loc) override {
            if (!matches_pl_locator(loc)) {
                return false;
            }
            input_open_.store(false);
            return true;
        }

        bool DoInputLocatorsMatch(const Locator& a,
                                  const Locator& b) const override {
            return a.kind == b.kind && a.port == b.port &&
                   std::memcmp(a.address, b.address, 16) == 0;
        }

        LocatorList NormalizeLocator(const Locator& loc) override {
            LocatorList list;
            if (matches_pl_locator(loc)) {
                Locator normalized = loc;
                if (normalized.port == 0) {
                    normalized.port = desc_.pl_rx_port;
                }
                list.push_back(normalized);
            }
            return list;
        }

        void select_locators(LocatorSelector& selector) const override {
            selector.transport_starts();
        }

        bool is_local_locator(const Locator& loc) const override {
            return matches_pl_locator(loc);
        }

        TransportDescriptorInterface* get_configuration() override {
            return &desc_;
        }

        void AddDefaultOutputLocator(LocatorList&) override {}

        bool getDefaultMetatrafficMulticastLocators(LocatorList&,
                                                    uint32_t) const override {
            return false;
        }

        bool getDefaultMetatrafficUnicastLocators(LocatorList&,
                                                  uint32_t) const override {
            return false;
        }

        bool getDefaultUnicastLocators(LocatorList&, uint32_t) const override {
            // Do not auto-add <pl_ip> to builtin/default endpoints; only
            // DataReaderQos with explicit unicast_locator_list uses this
            // transport.
            return false;
        }

        bool fillMetatrafficMulticastLocator(Locator&,
                                             uint32_t) const override {
            return false;
        }

        bool fillMetatrafficUnicastLocator(Locator&, uint32_t) const override {
            return false;
        }

        bool configureInitialPeerLocator(Locator&, const PortParameters&,
                                         uint32_t,
                                         LocatorList&) const override {
            return false;
        }

        bool fillUnicastLocator(Locator& loc, uint32_t) const override {
            if (loc.kind == LOCATOR_KIND_UDPv4 &&
                extract_ipv4(loc) == desc_.pl_ip) {
                if (loc.port == 0) {
                    loc.port = desc_.pl_rx_port;
                }
                return true;
            }
            return false;
        }

        uint32_t max_recv_buffer_size() const override {
            return desc_.maxMessageSize;
        }

       private:
        static uint32_t extract_ipv4(const Locator& loc) {
            return (static_cast<uint32_t>(loc.address[12]) << 24) |
                   (static_cast<uint32_t>(loc.address[13]) << 16) |
                   (static_cast<uint32_t>(loc.address[14]) << 8) |
                   static_cast<uint32_t>(loc.address[15]);
        }

        bool matches_pl_locator(const Locator& loc) const {
            if (loc.kind != LOCATOR_KIND_UDPv4) {
                return false;
            }
            if (extract_ipv4(loc) != desc_.pl_ip) {
                return false;
            }
            return loc.port == 0 || loc.port == desc_.pl_rx_port;
        }

        FpgaPlTransportDescriptor desc_;
        std::atomic<bool> input_open_{false};
    };

    inline eprosima::fastdds::rtps::TransportInterface*
    FpgaPlTransportDescriptor::create_transport() const {
        return new FpgaPlTransport(*this);
    }

}  // namespace fastdds_fpga

#endif  // _FPGA_PL_TRANSPORT_HPP_
