#ifndef USB_H
#define USB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void debug_print(const char *message);
void USB_CommandReceived(const uint8_t *data, uint32_t len);
bool receive_command(char *out, size_t size);

#endif /* USB_H */
