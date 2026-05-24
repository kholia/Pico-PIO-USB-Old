#ifndef _TUSB_CONFIG_H_
#define _TUSB_CONFIG_H_

#ifdef __cplusplus
 extern "C" {
#endif

#define CFG_TUSB_OS               OPT_OS_PICO

// Enable host stack with pio-usb
#define CFG_TUH_ENABLED           1
#define CFG_TUH_RPI_PIO_USB       1

// Enable device stack for CDC stdio
#define CFG_TUD_ENABLED           1
#define CFG_TUD_CDC               1
#define CFG_TUD_CDC_RX_BUFSIZE    512
#define CFG_TUD_CDC_TX_BUFSIZE    512
#define CFG_TUD_ENDPOINT0_SIZE    64

#define CFG_TUH_ENUMERATION_BUFSIZE 512
#define CFG_TUH_HUB                 1
#define CFG_TUH_DEVICE_MAX          (CFG_TUH_HUB ? 4 : 1)
#define CFG_TUH_API_EDPT_XFER       1

#define CFG_TUH_CONFIG_BUFSIZE      512

// Enable debug messages
#ifndef CFG_TUSB_DEBUG
#define CFG_TUSB_DEBUG              2
#endif

#define CFG_TUSB_DEBUG_PRINTF       host_audio_debug_printf

#ifdef __cplusplus
 }
#endif

#endif
