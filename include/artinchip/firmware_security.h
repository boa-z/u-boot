/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef D213_FIRMWARE_SECURITY_H
#define D213_FIRMWARE_SECURITY_H
static inline void firmware_security_init(void) {}
static inline void firmware_security_decrypt(void *buf, unsigned int len)
{ (void)buf; (void)len; }
#endif
