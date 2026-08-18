/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/multi_heap/shared_multi_heap.h>

#if defined(CONFIG_ESP_WIFI_HEAP_SPIRAM) || defined(CONFIG_ESP_BT_HEAP_SPIRAM)
#include <zephyr/spinlock.h>

/* Serialise the EXTERNAL shared_multi_heap region.
 *
 * shared_multi_heap is a bare sys_heap: shared_multi_heap_aligned_alloc() ->
 * sys_multi_heap_aligned_alloc() -> sys_heap_aligned_alloc(), and NONE of those
 * layers takes a lock. sys_heap.h states the contract outright: "The sys_heap
 * implementation is not internally synchronized. No two sys_heap functions
 * should operate on the same heap at the same time. All locking must be
 * provided by the user."
 *
 * Nothing provided it. In SPIRAM mode every WiFi, coex and WPA-supplicant
 * allocation and free lands in this one region, from the WiFi driver's tasks,
 * the supplicant's callbacks and (these wrappers are IRAM_ATTR) interrupt
 * context. A free that preempts an alloc mid-update leaves the chunk headers
 * inconsistent, which surfaces LATER and ELSEWHERE as "memory allocation
 * failed" or "os_heap: heap corruption (buffer overflow?)" followed by a fatal
 * exception — a signature that reads like a leak or an overrun and is neither.
 *
 * The SYSTEM heap alternative has never had this exposure: k_malloc/k_free go
 * through k_heap, which holds a spinlock across every heap operation. This does
 * the same for the SPIRAM path. A spinlock (not a mutex) because these wrappers
 * may run in ISR context; it masks interrupts on the calling CPU first, so an
 * allocating ISR cannot preempt a holder and self-deadlock.
 */
extern struct k_spinlock esp_smh_ext_lock;   /* defined in port/heap/heap_caps_zephyr.c */

static inline void *esp_smh_ext_aligned_alloc(size_t _align, size_t _bytes)
{
	k_spinlock_key_t key = k_spin_lock(&esp_smh_ext_lock);
	void *p = shared_multi_heap_aligned_alloc(SMH_REG_ATTR_EXTERNAL, _align, _bytes);

	k_spin_unlock(&esp_smh_ext_lock, key);
	return p;
}

static inline void esp_smh_ext_free(void *_mem)
{
	k_spinlock_key_t key = k_spin_lock(&esp_smh_ext_lock);

	shared_multi_heap_free(_mem);
	k_spin_unlock(&esp_smh_ext_lock, key);
}
#endif /* CONFIG_ESP_WIFI_HEAP_SPIRAM || CONFIG_ESP_BT_HEAP_SPIRAM */

/* Select heap to be used for WiFi adapter and WPA supplicant */
#if defined(CONFIG_ESP_WIFI_HEAP_SYSTEM)

#define esp_wifi_malloc_func(_size)         k_malloc(_size)
#define esp_wifi_calloc_func(_nmemb, _size) k_calloc(_nmemb, _size)
#define esp_wifi_realloc_func(_ptr, _size)  k_realloc(_ptr, _size)
#define esp_wifi_free_func(_mem)            k_free(_mem)

#define os_wpa_malloc_func(_size)         k_malloc(_size)
#define os_wpa_realloc_func(_ptr, _size)  k_realloc(_ptr, _size)
#define os_wpa_calloc_func(_nmemb, _size) k_calloc(_nmemb, _size)
#define os_wpa_free_func(_mem)            k_free(_mem)

#elif defined(CONFIG_ESP_WIFI_HEAP_SPIRAM)

#include <esp_memory_utils.h>

static inline void* esp_wifi_malloc_func(size_t _size)
{
	return esp_smh_ext_aligned_alloc(32, _size);
}

static inline void* esp_wifi_calloc_func(size_t _nmemb, size_t _size)
{
	void *p = esp_smh_ext_aligned_alloc(32, _nmemb * _size);
	if (p) {
		memset(p, 0, _nmemb * _size);
	}
	return p;
}

static inline void* esp_wifi_realloc_func(void *_ptr, size_t _size)
{
	return shared_multi_heap_realloc(SMH_REG_ATTR_EXTERNAL, _ptr, _size);
}

static inline void esp_wifi_free_func(void *_mem)
{
	if (esp_ptr_in_dram(_mem)) {
		k_free(_mem);
	} else {
		esp_smh_ext_free(_mem);
	}
}

static inline void* os_wpa_malloc_func(size_t _size)
{
	return esp_smh_ext_aligned_alloc(32, _size);
}

static inline void* os_wpa_realloc_func(void *_ptr, size_t _size)
{
	if (_ptr) {
		esp_wifi_free_func(_ptr);
	}
	return os_wpa_malloc_func(_size);
}

static inline void* os_wpa_calloc_func(size_t _nmemb, size_t _size)
{
	void *p = os_wpa_malloc_func(_nmemb * _size);   /* locked via esp_smh_ext_aligned_alloc */
	if (p) {
		memset(p, 0, _nmemb * _size);
	}
	return p;
}
static inline void os_wpa_free_func(void *_mem)
{
	esp_wifi_free_func(_mem);
}

#else

#define esp_wifi_malloc_func(_size)         malloc(_size)
#define esp_wifi_calloc_func(_nmemb, _size) calloc(_nmemb, _size)
#define esp_wifi_realloc_func(_ptr, _size)  realloc(_ptr, _size)
#define esp_wifi_free_func(_mem)            free(_mem)

#define os_wpa_malloc_func(_size)         malloc(_size)
#define os_wpa_realloc_func(_ptr, _size)  realloc(_ptr, _size)
#define os_wpa_calloc_func(_nmemb, _size) calloc(_nmemb, _size)
#define os_wpa_free_func(_mem)            free(_mem)

#endif

/* Select heap to be used for BLE adapter */
#if defined(CONFIG_ESP_BT_HEAP_SYSTEM)

#define esp_bt_malloc_func(_size) k_malloc(_size)
#define esp_bt_calloc_func(_nmemb, _size) k_calloc(_nmemb, _size)
#define esp_bt_realloc_func(_ptr, _size) k_realloc(_ptr, _size)
#define esp_bt_free_func(_mem)    k_free(_mem)

#elif defined(CONFIG_ESP_BT_HEAP_SPIRAM)

static inline void* esp_bt_malloc_func(size_t _size)
{
	return esp_smh_ext_aligned_alloc(32, _size);
}

static inline void* esp_bt_calloc_func(size_t _nmemb, size_t _size)
{
	void *p = esp_smh_ext_aligned_alloc(32, _nmemb * _size);
	if (p) {
		memset(p, 0, _nmemb * _size);
	}
	return p;
}

static inline void* esp_bt_realloc_func(void *_ptr, size_t _size)
{
	if (_ptr) {
		esp_smh_ext_free(_ptr);
	}
	return esp_bt_malloc_func(_size);
}

static inline void esp_bt_free_func(void *_mem)
{
	esp_smh_ext_free(_mem);
}

#else

#define esp_bt_malloc_func(_size) malloc(_size)
#define esp_bt_calloc_func(_nmemb, _size) calloc(_nmemb, _size)
#define esp_bt_realloc_func(_ptr, _size) realloc(_ptr, _size)
#define esp_bt_free_func(_mem)    free(_mem)

#endif
