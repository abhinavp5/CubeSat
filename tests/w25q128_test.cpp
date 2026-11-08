// cc -c third_party/littlefs/lfs_util.c -o /tmp/lfs_util.o &&
// c++ -std=c++17 -I App/drivers/Inc -I third_party/littlefs tests/w25q128_test.cpp /tmp/lfs_util.o && ./a.out
#define W25Q128_HOST_TEST
#include "flash.h"
#include "lfs_util.h"

#include <cstdio>
#include <cstdlib>

static void expect(bool ok, const char *msg) {
  if (!ok) {
    fprintf(stderr, "fail: %s\n", msg);
    exit(1);
  }
}

// Number of page programs W25Q128::write issues for (addr, len)
static int pages(uint32_t addr, uint32_t len) {
  int n = 0;
  while (len > 0) {
    const uint32_t c = w25q::page_chunk(addr, len);
    expect(c > 0, "chunk never 0");
    expect(addr / 256 == (addr + c - 1) / 256, "chunk stays in one page");
    addr += c;
    len -= c;
    ++n;
  }
  return n;
}

int main() {
  expect(w25q::page_chunk(0, 256) == 256, "exact page");
  expect(w25q::page_chunk(0, 300) == 256, "longer than a page");
  expect(w25q::page_chunk(100, 300) == 156, "mid-page start");
  expect(w25q::page_chunk(100, 50) == 50, "fits in page");
  expect(w25q::page_chunk(255, 1) == 1, "last byte of page");
  expect(w25q::page_chunk(255, 2) == 1, "crosses at 255");
  expect(pages(0, 1000) == 4, "1000 B aligned");
  expect(pages(200, 1000) == 5, "1000 B from mid-page");
  expect(pages(w25q::kSize - 256, 256) == 1, "last page");

  // The console's CRC must match zlib.crc32 in tools/flash_dump.py
  const char check[] = "123456789";
  expect((lfs_crc(0xFFFFFFFF, check, 9) ^ 0xFFFFFFFF) == 0xCBF43926,
         "CRC-32 check value");

  printf("w25q128 ok\n");
  return 0;
}
