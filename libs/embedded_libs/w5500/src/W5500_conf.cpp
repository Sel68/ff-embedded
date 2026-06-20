#include "W5500_conf.h"

#include "NetworkConfig.h"
#include "Uart.h"

bool W5500_init(W5500_def* w5500_def) {
  w5500_def->msDelay(150);

  // 1. Reset the chip
  w5500_def->write_rst_pin(0);
  w5500_def->msDelay(10);  // 10ms — well above the 500us minimum required in datasheet

  // 2. Turn the chip on
  w5500_def->write_rst_pin(1);
  w5500_def->msDelay(150);  // wait for W5500 to finish internal init — datasheet says 150ms

  // register the slave/chip select and deselect
  reg_wizchip_cs_cbfunc(w5500_def->W5500_cs_select, w5500_def->W5500_cs_deselect);

  // register byte to byte SPI callbacks
  reg_wizchip_spi_cbfunc(w5500_def->W5500_read_byte, w5500_def->W5500_write_byte);

  // register burst SPI callbacks
  reg_wizchip_spiburst_cbfunc(w5500_def->W5500_read_burst, w5500_def->W5500_write_burst);

  /**
      Initializes WIZCHIP with socket buffer size
      txsize: Socket tx buffer sizes. If null, initialized the default size 2KB.
      rxsize: Socket rx buffer sizes. If null, initialized the default size 2KB.
      @return 0 : succcess,
             -1 : fail. Invalid buffer size
  */
  /*
  We must also set the tx, rx buffer sizes. As per data sheet, the W5500 has
  8 sockets. The total memory for the TX buffers of all sockets is 16KB. Same
  for RX buffers. Thus, we must set the sizes in such a way that they add up to
  16KB
  */

  uint8_t txsize[8] = {2, 2, 2, 2, 2, 2, 2, 2};
  uint8_t rxsize[8] = {2, 2, 2, 2, 2, 2, 2, 2};

  int rv;
  if ((rv = wizchip_init(txsize, rxsize)) == -1) {
    // ERROR
    return false;
  }

  // setting up the netinfo
  wizchip_setnetinfo(w5500_def->wizNetInfo);

  return true;
}

/*
After configuration of the basic wiznet library, we can now use the BSD type
sockets (with few exceptions) which are available to us by the ioDriverLibrary.

Sockets functions available
- socket(): int8_t  socket(uint8_t sn, uint8_t protocol, uint16_t port, uint8_t
flag);
- listen()
- connect()
- recv()
- send()
- recvfrom()
- sendto()
- closesocket()</b></td> <td>O<br>close() & disconnect()</td> <td>O</td>   </tr>

NOTES:
When the listen SOCKET accepts a connection request from a client, it keeps
listening.

Because there's no accept() in WIZnet SOCKET APIs, when the listen SOCKET
accepts a connection request from a client, it is changed in order to
communicate with the client.
*/

// Ok, the messages received must be less than 1472 or else we have the problem
// of packet loss and would have to deal with fragmentation. Right now, the recv
// would always get the entire packet.

bool W5500_recv_buf_ethernet(uint8_t sn, const uint8_t* ip_, const uint16_t port_, uint8_t* buf,
                             uint16_t& buflen) {
static uint8_t src_ip[4];
static uint16_t src_port;

  switch (getSn_SR(sn)) {
    case SOCK_CLOSED: {
      socket(sn, Sn_MR_UDP, NetworkConfig::base_station_port, 0);
      UART_PRINTF(COLOR_RED
                  "[W5500_recv_buf_ethernet]: socket closed. Reopening socket" COLOR_RESET "\r\n");
      return false;
    }
    case SOCK_UDP: {
      int received_size = getSn_RX_RSR(0);
      // UART_PRINTF(COLOR_RED
            // "[W5500_recv_buf_ethernet]: Received Size: %d" COLOR_RESET "\r\n", received_size);
      if (received_size > 0) {
        int32_t len = recvfrom(sn, buf, received_size, src_ip, &src_port);

        if (len > 0) {
          buf[len] = '\0';
          buflen = len;
          return true;
        } else {
          UART_PRINTF(COLOR_RED "[W5500_recv_buf_ethernet]: recvfrom failed. len = %d" COLOR_RESET
                                "\r\n",
                      len);
          return false;
        }
      } else {
        UART_PRINTF(COLOR_RED
                    "[W5500_recv_buf_ethernet]: No data received. received_size = %d" COLOR_RESET
                    "\r\n",
                    received_size);
        return false;
      }
      break;
    }
    default:
      return false;
  }

  return true;
}

bool W5500_send_buf_ethernet(uint8_t sn, uint8_t* buf, uint16_t buflen, const uint8_t* targetIP,
                             const uint16_t targetPORT) {
  static uint8_t target_ip[] = {targetIP[0], targetIP[1], targetIP[2], targetIP[3]};
  static uint16_t target_port = targetPORT;

  switch (getSn_SR(sn)) {
    case SOCK_CLOSED: {
      socket(sn, Sn_MR_UDP, NetworkConfig::base_station_port, 0);
      return false;
    } break;

    case SOCK_UDP: {
      int32_t rv = sendto(sn, buf, buflen, target_ip, target_port);
      if (rv < 0) {
        close(sn);
        return false;
      }
      break;
    }
  }

  return true;
}