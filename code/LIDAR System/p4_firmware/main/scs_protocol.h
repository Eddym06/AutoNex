#ifndef SCS_PROTOCOL_H
#define SCS_PROTOCOL_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef struct { uint8_t frame[259]; size_t count, expected; } scs_parser_t;
/* Devuelve 0 si no cabe o si los parametros son invalidos. */
size_t scs_packet(uint8_t *out, size_t cap, uint8_t id, uint8_t instruction,
                  const uint8_t *params, size_t n);
/* Consume un byte; true solo ante estado sin error, ID y checksum correctos. */
bool scs_status_byte(scs_parser_t *parser, uint8_t byte, uint8_t id);
/* Mapea angulo efectivo de rueda a posicion SCS, con limites asimetricos y zona muerta
 * (unidades que el servo gira antes de que la rueda empiece a moverse) por lado. */
bool scs_steering_position(float degrees, float left_deg, float right_deg,
                           int left, int center, int right,
                           int left_deadband, int right_deadband, uint16_t *position);
#endif
