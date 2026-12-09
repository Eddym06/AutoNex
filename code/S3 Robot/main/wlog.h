#ifndef WLOG_H
#define WLOG_H
#include <stddef.h>

/* Logs por WiFi: copia cada linea de log en un anillo de 8 KB y la manda por UDP broadcast (puerto 4444).
 * Tambien se puede leer el anillo con GET /api/log. No escribe en la consola (USB/UART0), asi no bloquea. */
void wlog_start(void);
/* Copia hasta cap-1 bytes del final del anillo; devuelve el largo. */
size_t wlog_snapshot(char *out, size_t cap);

#endif
