// Журнал ошибок и событий (ТЗ, раздел 10): последние 32 в памяти, номера с 1 от включения.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EVENTS_KEEP 32
#define EVENTS_KEPT_MAX 8      // warnings and errors of the link that outlive a reboot

typedef struct {
    uint32_t num;
    uint32_t t_ms;
    char     level;      // 'E', 'W', 'I'
    char     code[24];
    char     text[72];
} event_t;

// Добавить событие и напечатать его в лог. Можно звать из любой задачи, не из прерывания.
void events_add(char level, const char *code, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

// events_add, and a warning or an error is also kept in NVS (the last EVENTS_KEPT_MAX, at most 16 writes per boot).
// For the rare events of the Bluetooth link. Not before events_restore.
void events_add_kept(char level, const char *code, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

// Adds the kept events of the earlier boots to the journal with the text "prev boot <text>", and forgets those older
// than 3 boots. NVS is already initialized; call it before the BOOT event.
void events_restore(void);

// Номер последнего события, 0 если их не было.
uint32_t events_last(void);

// Событие с номером num; false, если его нет или оно уже вытеснено из журнала.
bool events_get(uint32_t num, event_t *out);

#ifdef __cplusplus
}
#endif
