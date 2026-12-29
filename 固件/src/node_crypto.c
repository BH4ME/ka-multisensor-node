#include "protocol.h"

#include <string.h>

typedef struct {
    uint32_t state[8];
    uint64_t bit_count;
    uint8_t block[64];
    size_t block_length;
} sha256_ctx_t;

static const uint32_t k256[64] = {
    0x428A2F98u, 0x71374491u, 0xB5C0FBCFu, 0xE9B5DBA5u,
    0x3956C25Bu, 0x59F111F1u, 0x923F82A4u, 0xAB1C5ED5u,
    0xD807AA98u, 0x12835B01u, 0x243185BEu, 0x550C7DC3u,
    0x72BE5D74u, 0x80DEB1FEu, 0x9BDC06A7u, 0xC19BF174u,
    0xE49B69C1u, 0xEFBE4786u, 0x0FC19DC6u, 0x240CA1CCu,
    0x2DE92C6Fu, 0x4A7484AAu, 0x5CB0A9DCu, 0x76F988DAu,
    0x983E5152u, 0xA831C66Du, 0xB00327C8u, 0xBF597FC7u,
    0xC6E00BF3u, 0xD5A79147u, 0x06CA6351u, 0x14292967u,
    0x27B70A85u, 0x2E1B2138u, 0x4D2C6DFCu, 0x53380D13u,
    0x650A7354u, 0x766A0ABBu, 0x81C2C92Eu, 0x92722C85u,
    0xA2BFE8A1u, 0xA81A664Bu, 0xC24B8B70u, 0xC76C51A3u,
    0xD192E819u, 0xD6990624u, 0xF40E3585u, 0x106AA070u,
    0x19A4C116u, 0x1E376C08u, 0x2748774Cu, 0x34B0BCB5u,
    0x391C0CB3u, 0x4ED8AA4Au, 0x5B9CCA4Fu, 0x682E6FF3u,
    0x748F82EEu, 0x78A5636Fu, 0x84C87814u, 0x8CC70208u,
    0x90BEFFFAu, 0xA4506CEBu, 0xBEF9A3F7u, 0xC67178F2u
};

static uint32_t rotr(uint32_t value, uint32_t shift)
{
    return (value >> shift) | (value << (32u - shift));
}

static void sha256_transform(sha256_ctx_t *ctx, const uint8_t block[64])
{
    uint32_t words[64];
    for (size_t index = 0u; index < 16u; ++index) {
        size_t offset = index * 4u;
        words[index] = ((uint32_t)block[offset] << 24u) |
                       ((uint32_t)block[offset + 1u] << 16u) |
                       ((uint32_t)block[offset + 2u] << 8u) |
                       (uint32_t)block[offset + 3u];
    }
    for (size_t index = 16u; index < 64u; ++index) {
        uint32_t s0 = rotr(words[index - 15u], 7u) ^
                      rotr(words[index - 15u], 18u) ^
                      (words[index - 15u] >> 3u);
        uint32_t s1 = rotr(words[index - 2u], 17u) ^
                      rotr(words[index - 2u], 19u) ^
                      (words[index - 2u] >> 10u);
        words[index] = words[index - 16u] + s0 + words[index - 7u] + s1;
    }

    uint32_t a = ctx->state[0];
    uint32_t b = ctx->state[1];
    uint32_t c = ctx->state[2];
    uint32_t d = ctx->state[3];
    uint32_t e = ctx->state[4];
    uint32_t f = ctx->state[5];
    uint32_t g = ctx->state[6];
    uint32_t h = ctx->state[7];

    for (size_t index = 0u; index < 64u; ++index) {
        uint32_t s1 = rotr(e, 6u) ^ rotr(e, 11u) ^ rotr(e, 25u);
        uint32_t choose = (e & f) ^ ((~e) & g);
        uint32_t temp1 = h + s1 + choose + k256[index] + words[index];
        uint32_t s0 = rotr(a, 2u) ^ rotr(a, 13u) ^ rotr(a, 22u);
        uint32_t majority = (a & b) ^ (a & c) ^ (b & c);
        uint32_t temp2 = s0 + majority;
        h = g;
        g = f;
        f = e;
        e = d + temp1;
        d = c;
        c = b;
        b = a;
        a = temp1 + temp2;
    }

    ctx->state[0] += a;
    ctx->state[1] += b;
    ctx->state[2] += c;
    ctx->state[3] += d;
    ctx->state[4] += e;
    ctx->state[5] += f;
    ctx->state[6] += g;
    ctx->state[7] += h;
}

static void sha256_init(sha256_ctx_t *ctx)
{
    ctx->state[0] = 0x6A09E667u;
    ctx->state[1] = 0xBB67AE85u;
    ctx->state[2] = 0x3C6EF372u;
    ctx->state[3] = 0xA54FF53Au;
    ctx->state[4] = 0x510E527Fu;
    ctx->state[5] = 0x9B05688Cu;
    ctx->state[6] = 0x1F83D9ABu;
    ctx->state[7] = 0x5BE0CD19u;
    ctx->bit_count = 0u;
    ctx->block_length = 0u;
}

static void sha256_update(sha256_ctx_t *ctx, const uint8_t *data, size_t length)
{
    if (data == NULL || length == 0u) {
        return;
    }
    ctx->bit_count += (uint64_t)length * 8u;
    while (length > 0u) {
        size_t copy_length = 64u - ctx->block_length;
        if (copy_length > length) {
            copy_length = length;
        }
        memcpy(&ctx->block[ctx->block_length], data, copy_length);
        ctx->block_length += copy_length;
        data += copy_length;
        length -= copy_length;
        if (ctx->block_length == 64u) {
            sha256_transform(ctx, ctx->block);
            ctx->block_length = 0u;
        }
    }
}

static void sha256_final(sha256_ctx_t *ctx, uint8_t digest[32])
{
    ctx->block[ctx->block_length++] = 0x80u;
    if (ctx->block_length > 56u) {
        while (ctx->block_length < 64u) {
            ctx->block[ctx->block_length++] = 0u;
        }
        sha256_transform(ctx, ctx->block);
        ctx->block_length = 0u;
    }
    while (ctx->block_length < 56u) {
        ctx->block[ctx->block_length++] = 0u;
    }
    for (size_t index = 0u; index < 8u; ++index) {
        ctx->block[56u + index] = (uint8_t)(ctx->bit_count >> (56u - index * 8u));
    }
    sha256_transform(ctx, ctx->block);

    for (size_t index = 0u; index < 8u; ++index) {
        digest[index * 4u] = (uint8_t)(ctx->state[index] >> 24u);
        digest[index * 4u + 1u] = (uint8_t)(ctx->state[index] >> 16u);
        digest[index * 4u + 2u] = (uint8_t)(ctx->state[index] >> 8u);
        digest[index * 4u + 3u] = (uint8_t)ctx->state[index];
    }
}

static void hmac_sha256(const uint8_t *key,
                        size_t key_length,
                        const uint8_t *message,
                        size_t message_length,
                        uint8_t digest[32])
{
    uint8_t key_block[64] = {0};
    uint8_t inner_pad[64];
    uint8_t outer_pad[64];
    uint8_t inner_hash[32];
    sha256_ctx_t ctx;

    if (key_length > sizeof(key_block)) {
        sha256_init(&ctx);
        sha256_update(&ctx, key, key_length);
        sha256_final(&ctx, key_block);
    } else if (key != NULL && key_length > 0u) {
        memcpy(key_block, key, key_length);
    }
    for (size_t index = 0u; index < sizeof(key_block); ++index) {
        inner_pad[index] = (uint8_t)(key_block[index] ^ 0x36u);
        outer_pad[index] = (uint8_t)(key_block[index] ^ 0x5Cu);
    }

    sha256_init(&ctx);
    sha256_update(&ctx, inner_pad, sizeof(inner_pad));
    sha256_update(&ctx, message, message_length);
    sha256_final(&ctx, inner_hash);

    sha256_init(&ctx);
    sha256_update(&ctx, outer_pad, sizeof(outer_pad));
    sha256_update(&ctx, inner_hash, sizeof(inner_hash));
    sha256_final(&ctx, digest);
}

void node_frame_auth_tag(const uint8_t *key,
                         size_t key_length,
                         const uint8_t *data,
                         size_t length,
                         uint8_t tag[NODE_FRAME_AUTH_BYTES])
{
    uint8_t digest[32];
    if (tag == NULL) {
        return;
    }
    memset(tag, 0, NODE_FRAME_AUTH_BYTES);
    if (key == NULL || key_length == 0u || data == NULL) {
        return;
    }
    hmac_sha256(key, key_length, data, length, digest);
    memcpy(tag, digest, NODE_FRAME_AUTH_BYTES);
}

void node_stream_xor(const uint8_t *key,
                     size_t key_length,
                     uint64_t device_id,
                     uint32_t sequence,
                     uint8_t message_type,
                     uint8_t *data,
                     size_t length)
{
    uint8_t nonce[17];
    size_t offset = 0u;
    uint32_t block_counter = 0u;

    if (data == NULL || length == 0u || key == NULL || key_length == 0u) {
        return;
    }

    while (offset < length) {
        uint8_t digest[32];
        for (size_t index = 0u; index < 8u; ++index) {
            nonce[index] = (uint8_t)(device_id >> (index * 8u));
        }
        for (size_t index = 0u; index < 4u; ++index) {
            nonce[8u + index] = (uint8_t)(sequence >> (index * 8u));
            nonce[12u + index] = (uint8_t)(block_counter >> (index * 8u));
        }
        nonce[16u] = message_type;
        hmac_sha256(key, key_length, nonce, sizeof(nonce), digest);

        for (size_t index = 0u; index < sizeof(digest) && offset < length; ++index) {
            data[offset++] ^= digest[index];
        }
        ++block_counter;
    }
}
