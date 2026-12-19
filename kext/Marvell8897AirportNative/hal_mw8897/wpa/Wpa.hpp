// SPDX-License-Identifier: GPL-2.0-only
// Shared declarations for the WPA implementation.

#pragma once

#include <stdint.h>

extern "C" {
void wpaSha1(const uint8_t *data, uint32_t len, uint8_t out[20]);
void wpaHmacSha1(const uint8_t *key, uint32_t klen,
                 const uint8_t *data, uint32_t dlen, uint8_t out[20]);
void wpaAes128Encrypt(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]);
void wpaAes128Decrypt(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]);
void wpaAesCmac(const uint8_t key[16], const uint8_t *data, uint32_t len, uint8_t out[16]);
int wpaSelfTest(void);
void wpaDerivePmk(const uint8_t *pass, uint32_t passLen,
                  const uint8_t *ssid, uint32_t ssidLen,
                  uint8_t pmk[32]);
void wpaDerivePtk(const uint8_t pmk[32],
                  const uint8_t aa[6], const uint8_t spa[6],
                  const uint8_t anonce[32], const uint8_t snonce[32],
                  uint8_t ptk[64]);
int wpaAesUnwrap(const uint8_t kek[16], const uint8_t *in, uint32_t inLen, uint8_t *out);
int wpaHandshakeSelfTest(void);
int wpaBuildMsg2(const uint8_t *msg1, uint32_t msg1Len,
                 const uint8_t *rsnIe, uint32_t rsnLen,
                 const uint8_t pmk[32],
                 const uint8_t sta[6], const uint8_t ap[6],
                 uint8_t snonce[32], uint8_t ptk[64],
                 uint8_t *out, uint32_t outCap);
int wpaVerifyMsg3(const uint8_t *msg3, uint32_t msg3Len, const uint8_t ptk[64],
                  uint8_t *gtk, uint32_t *gtkLen);
int wpaBuildMsg4(const uint8_t *msg3, uint32_t msg3Len, const uint8_t ptk[64],
                 const uint8_t snonce[32], uint8_t *out, uint32_t outCap);
int wpaParseGroupMsg1(const uint8_t *msg1, uint32_t msg1Len, const uint8_t ptk[64],
                      uint8_t *gtk, uint32_t *gtkLen, uint8_t *keyIdx);
int wpaBuildGroupMsg2(const uint8_t *msg1, uint32_t msg1Len, const uint8_t ptk[64],
                      uint8_t *out, uint32_t outCap);
int wpaSuppSelfTest(void);
}

#define KEYINFO_VERSION_MASK  0x0007
#define KEYINFO_PAIRWISE      0x0008
#define KEYINFO_INSTALL       0x0040
#define KEYINFO_ACK           0x0080
#define KEYINFO_MIC           0x0100
#define KEYINFO_SECURE        0x0200
#define KEYINFO_ENCRYPTED     0x1000
