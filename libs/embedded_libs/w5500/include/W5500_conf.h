#ifndef W5500_CONF_H
#define W5500_CONF_H

/*
LIBRARY GUIDE:
Read this conf file and the W5500_init() in W5500_conf.c to understand the working of the library.


*/

// NOTE: All these defines live in the CMakeLists.txt to handle with redefine errors.

// These defines are as required by wizchip_conf.h to be defined by us. 
// Some of these are the default values but are again defined here for the better picture :-
// #define _WIZCHIP_ W5500 


#include "wizchip_conf.h"
#include "socket.h" // used in w5500.c
#include "W5500/w5500.h" // used in w5500.c


// TODO: W5500 also supports _WIZCHIP_IO_MODE_SPI_FDM_ : Look into that. 
// VDM (SPI interface mode for variable length data) is by the defactor ~ claude
// #define _WIZCHIP_IO_MODE_           _WIZCHIP_IO_MODE_SPI_VDM_


// In classical SPI, there is MOSI and MISO that can take 1 bit in each direction every 
// clock cycle.   
// Recent SPI standard extension enable the support where we can take 2 or more bits in each 
// direction each clock. These Dual and Quad SPI are half duplex unlike the classical SPI 
// which is full duplex. 
// 
// But W5500 only supports the single mode therefore we use the QSPI_SINGLE_MODE. 
// By SINGLE, here it means the data bits taken each clock cycle. 

// #define _WIZCHIP_QSPI_MODE_          QSPI_SINGLE_MODE



// In case, we use freeRTOS, we may have to define the callback functions (wizchip_cris_enter & wizchip_cris_exit) for the critical functions for 
// I/O functions.

// We can also instead register our own fucnctions using the reg_wizchip_cris_cb();

/**
    // wizchip_conf.h
    @brief Registers call back function for critical section of I/O functions such as
    \ref WIZCHIP_READ, @ref WIZCHIP_WRITE, @ref WIZCHIP_READ_BUF and @ref WIZCHIP_WRITE_BUF.
    @param cris_en : callback function for critical section enter.
    @param cris_ex : callback function for critical section exit.
    @todo Describe @ref WIZCHIP_CRITICAL_ENTER and @ref WIZCHIP_CRITICAL_EXIT marco or register your functions.
    @note If you do not describe or register, default functions(@ref wizchip_cris_enter & @ref wizchip_cris_exit) is called.
*/
// void reg_wizchip_cris_cbfunc(void(*cris_en)(void), void(*cris_ex)(void));



/**
    // wizchip_conf.h
    @brief Registers call back function for WIZCHIP select & deselect.
    @param cs_sel : callback function for WIZCHIP select
    @param cs_desel : callback fucntion for WIZCHIP deselect
    @todo Describe @ref wizchip_cs_select and @ref wizchip_cs_deselect function or register your functions.
*/
// void reg_wizchip_cs_cbfunc(void(*cs_sel)(void), void(*cs_desel)(void));

// Callback in our struct
// void W5500_cs_select(void);
// void W5500_cs_deselect(void);


/**
    // wizchip_conf.h
    @brief Registers call back function for SPI interface.
    @param spi_rb : callback function to read byte using SPI
    @param spi_wb : callback function to write byte using SPI
    @todo Describe \ref wizchip_spi_readbyte and \ref wizchip_spi_writebyte function
    or register your functions using reg_wizchip_spi_cbfunc. (notice the reg in the name)

    void reg_wizchip_spi_cbfunc(uint8_t (*spi_rb)(void), void (*spi_wb)(uint8_t wb));

    We can also define the function wizchip_spi_readbyte and wizchip_spi_writebyte
    for burst mode  to burst read and write using SPI and register them using 

    void reg_wizchip_spiburst_cbfunc(void (*spi_rb)(uint8_t* pBuf, uint16_t len), void (*spi_wb)(uint8_t* pBuf, uint16_t len));
*/

/** 
THe burst mode simply means that after the SPI has transferred one byte, the SS (Slave select or the chip select) 
doesn't go UP and then again low for the next byte, instead of that it remains LOW throught the transfer of all the bytes
which saves from a lot of overhed. 


Since we are using the variable data mode SPI using  _WIZCHIP_IO_MODE_SPI_VDM_ where data can be any number of bytes, 
we must define burst mode so that we can save up on the overhead.

Do note that, we must define both byte-to-byte and burst mode callback as for a byte transfer, the library 
falls back to the byte-to-byte callback.
**/

// we take these as callbacks
// void W5500_read_burst(uint8_t* pBuf, uint16_t len);
// void W5500_write_burst(uint8_t* pBuf, uint16_t len);

// uint8_t W5500_read_byte(void);
// void W5500_write_byte(uint8_t wb);


typedef struct {
  wiz_NetInfo* wizNetInfo;

  // four callbacks required for operatioin of spi
  void (*W5500_read_burst)(uint8_t *pBuf, uint16_t len);
  void (*W5500_write_burst)(uint8_t *pBuf, uint16_t len);
  uint8_t (*W5500_read_byte)(void);
  void (*W5500_write_byte)(uint8_t wb);

  void (*W5500_cs_select)(void);
  void (*W5500_cs_deselect)(void);

  void (*write_rst_pin)(int value);
  void (*msDelay)(uint32_t Delay);
} W5500_def;


bool W5500_init(W5500_def* w5500_def);


// functionality
bool W5500_send_buf_ethernet(uint8_t sn, uint8_t *buf, uint16_t buflen, const uint8_t *targetIP, const uint16_t targetPORT);
bool W5500_recv_buf_ethernet(uint8_t sn, const uint8_t* host_ip, const uint16_t listen_port, uint8_t *buf, uint16_t& buflen);



#endif