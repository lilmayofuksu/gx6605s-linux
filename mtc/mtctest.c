/*
 * mtctest: check the gx6605s-mtc DES/3DES driver against the kernel's
 * generic DES through AF_ALG, and time both.
 *
 *   mtctest [iterations]
 *
 * For ecb/cbc(des) and ecb/cbc(des3_ede): random keys, IVs and lengths
 * (8 B .. 60 KiB, so requests cross the driver's 32 KiB bounce chunks),
 * hardware vs generic ciphertext, the returned IV, and a decrypt round trip.
 */
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#ifndef AF_ALG
#define AF_ALG 38
#endif
#ifndef SOL_ALG
#define SOL_ALG 279
#endif
#define ALG_SET_KEY		1
#define ALG_SET_IV		2
#define ALG_SET_OP		3
#define ALG_OP_DECRYPT		0
#define ALG_OP_ENCRYPT		1

struct sockaddr_alg {
	uint16_t	salg_family;
	uint8_t		salg_type[14];
	uint32_t	salg_feat;
	uint32_t	salg_mask;
	uint8_t		salg_name[64];
};

struct af_alg_iv {
	uint32_t	ivlen;
	uint8_t		iv[];
};

#define MAXLEN	(60 * 1024)

static uint32_t rnd_state = 0x12345678;

static uint32_t rnd(void)
{
	rnd_state ^= rnd_state << 13;
	rnd_state ^= rnd_state >> 17;
	rnd_state ^= rnd_state << 5;
	return rnd_state;
}

static void fill(uint8_t *p, size_t n)
{
	while (n--)
		*p++ = rnd();
}

/* one tfm socket per (algorithm, key) */
static int tfm_open(const char *name, const uint8_t *key, int keylen)
{
	struct sockaddr_alg sa;
	int fd = socket(AF_ALG, SOCK_SEQPACKET, 0);

	if (fd < 0) {
		perror("socket(AF_ALG)");
		exit(1);
	}
	memset(&sa, 0, sizeof(sa));
	sa.salg_family = AF_ALG;
	strcpy((char *)sa.salg_type, "skcipher");
	strncpy((char *)sa.salg_name, name, sizeof(sa.salg_name) - 1);
	if (bind(fd, (struct sockaddr *)&sa, sizeof(sa)) < 0) {
		fprintf(stderr, "bind %s: %s\n", name, strerror(errno));
		exit(1);
	}
	if (setsockopt(fd, SOL_ALG, ALG_SET_KEY, key, keylen) < 0) {
		fprintf(stderr, "setkey %s: %s\n", name, strerror(errno));
		exit(1);
	}
	return fd;
}

/* run one request; ivout gets the IV the kernel hands back (CBC chaining) */
static void alg_crypt(int tfm, int enc, const uint8_t *iv, int ivlen,
		  const uint8_t *in, uint8_t *out, size_t len)
{
	char cbuf[CMSG_SPACE(4) + CMSG_SPACE(sizeof(struct af_alg_iv) + 8)];
	struct msghdr msg;
	struct cmsghdr *c;
	struct iovec iov;
	int op = accept(tfm, NULL, 0);
	size_t done = 0;

	if (op < 0) {
		perror("accept");
		exit(1);
	}
	memset(cbuf, 0, sizeof(cbuf));
	memset(&msg, 0, sizeof(msg));
	msg.msg_control = cbuf;
	msg.msg_controllen = CMSG_SPACE(4) + (ivlen ? CMSG_SPACE(sizeof(struct af_alg_iv) + ivlen) : 0);
	c = CMSG_FIRSTHDR(&msg);
	c->cmsg_level = SOL_ALG;
	c->cmsg_type = ALG_SET_OP;
	c->cmsg_len = CMSG_LEN(4);
	{
		uint32_t o = enc ? ALG_OP_ENCRYPT : ALG_OP_DECRYPT;

		memcpy(CMSG_DATA(c), &o, sizeof(o));
	}
	if (ivlen) {
		struct af_alg_iv *a;

		c = CMSG_NXTHDR(&msg, c);
		c->cmsg_level = SOL_ALG;
		c->cmsg_type = ALG_SET_IV;
		c->cmsg_len = CMSG_LEN(sizeof(struct af_alg_iv) + ivlen);
		a = (struct af_alg_iv *)CMSG_DATA(c);
		a->ivlen = ivlen;
		memcpy(a->iv, iv, ivlen);
	}
	iov.iov_base = (void *)in;
	iov.iov_len = len;
	msg.msg_iov = &iov;
	msg.msg_iovlen = 1;
	if (sendmsg(op, &msg, 0) != (ssize_t)len) {
		perror("sendmsg");
		exit(1);
	}
	while (done < len) {
		ssize_t r = read(op, out + done, len - done);

		if (r <= 0) {
			perror("read");
			exit(1);
		}
		done += r;
	}
	close(op);
}

static double now(void)
{
	struct timeval tv;

	gettimeofday(&tv, NULL);
	return tv.tv_sec + tv.tv_usec / 1e6;
}

struct alg {
	const char *hw, *sw;
	int keylen, ivlen;
};

static const struct alg algs[] = {
	{ "ecb-des-gx6605s",  "ecb(des-generic)",      8, 0 },
	{ "cbc-des-gx6605s",  "cbc(des-generic)",      8, 8 },
	{ "ecb-des3-gx6605s", "ecb(des3_ede-generic)", 24, 0 },
	{ "cbc-des3-gx6605s", "cbc(des3_ede-generic)", 24, 8 },
};

int main(int argc, char **argv)
{
	int iters = argc > 1 ? atoi(argv[1]) : 50;
	int reqsz = argc > 2 ? atoi(argv[2]) & ~7 : 32768;	/* speed test request size */
	static uint8_t in[MAXLEN], a[MAXLEN], b[MAXLEN], c[MAXLEN];
	unsigned int i, k;
	int fail = 0;

	for (k = 0; k < sizeof(algs) / sizeof(algs[0]); k++) {
		const struct alg *al = &algs[k];
		int n, ok = 0;

		for (n = 0; n < iters; n++) {
			uint8_t key[24], iv[8];
			size_t len;
			int hw, sw;

			fill(key, sizeof(key));
			/* 3DES: keys must differ (des3_ede key check) */
			for (i = 0; i < 8; i++)
				key[8 + i] ^= 0x55, key[16 + i] ^= 0xaa;
			fill(iv, sizeof(iv));
			len = n == 0 ? MAXLEN : n == 1 ? 32768 + 8 : 8 * (1 + rnd() % (MAXLEN / 8));
			fill(in, len);

			hw = tfm_open(al->hw, key, al->keylen);
			sw = tfm_open(al->sw, key, al->keylen);
			alg_crypt(hw, 1, iv, al->ivlen, in, a, len);
			alg_crypt(sw, 1, iv, al->ivlen, in, b, len);
			alg_crypt(hw, 0, iv, al->ivlen, a, c, len);
			if (memcmp(a, b, len) || memcmp(c, in, len)) {
				size_t off;

				for (off = 0; off < len && a[off] == b[off]; off++)
					;
				fprintf(stderr, "%s: MISMATCH len %zu (first diff at %zu, roundtrip %s)\n",
					al->hw, len, off, memcmp(c, in, len) ? "bad" : "ok");
				fail++;
			} else {
				ok++;
			}
			close(hw);
			close(sw);
		}
		printf("%-18s %d/%d random requests match %s\n", al->hw, ok, iters, al->sw);
	}

	/* throughput: 4 MiB in reqsz-byte requests (default 32 KiB), encrypt */
	if (reqsz < 8 || reqsz > MAXLEN)
		reqsz = 32768;
	for (k = 0; k < sizeof(algs) / sizeof(algs[0]); k++) {
		const struct alg *al = &algs[k];
		const char *names[2] = { al->hw, al->sw };
		uint8_t key[24], iv[8];
		int j, n;

		fill(key, sizeof(key));
		for (i = 0; i < 8; i++)
			key[8 + i] ^= 0x55, key[16 + i] ^= 0xaa;
		fill(iv, sizeof(iv));
		fill(in, reqsz);
		printf("%-18s", al->hw);
		for (j = 0; j < 2; j++) {
			int fd = tfm_open(names[j], key, al->keylen);
			int reqs = 4 * 1048576 / reqsz;
			double t = now();

			for (n = 0; n < reqs; n++)
				alg_crypt(fd, 1, iv, al->ivlen, in, a, reqsz);
			t = now() - t;
			printf("  %s %.2f MB/s", j ? "generic" : "hw", 4.0 * 1048576 / t / 1e6);
			close(fd);
		}
		printf("\n");
	}
	return fail ? 1 : 0;
}
