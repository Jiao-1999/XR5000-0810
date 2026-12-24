/* 内部摘要与认证接口，供申请码、授权码及存储记录校验使用。 */
#ifndef LICENSE_CRYPTO_H
#define LICENSE_CRYPTO_H
#include <stddef.h>
#include <stdint.h>
void lic_zero(void *p, size_t n);
void lic_sha256(const uint8_t *data, size_t n, uint8_t out[32]);
void lic_hmac(const uint8_t key[32], const uint8_t *data, size_t n, uint8_t out[32]);
int lic_equal(const uint8_t *a, const uint8_t *b, size_t n);
#endif
