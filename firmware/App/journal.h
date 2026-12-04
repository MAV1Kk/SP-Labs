#ifndef SEALSLOPE_JOURNAL_H
#define SEALSLOPE_JOURNAL_H

#include "trial.h"

#define JOURNAL_PAGE_BYTES 2048u
#define JOURNAL_RECORD_BYTES 32u
#define JOURNAL_KEEP 32u
#define JOURNAL_TOTAL_SLOTS (2u * JOURNAL_PAGE_BYTES / JOURNAL_RECORD_BYTES)

#ifdef SEAL_QP
typedef enum { MEDIA_BUSY, MEDIA_DONE, MEDIA_FAILED } MediaProgress;
#endif

typedef struct {
    void *context;
    void (*read)(void *context, uint16_t offset, void *data, uint16_t length);
    bool (*program)(void *context, uint16_t offset, uint64_t bits);
    bool (*erase)(void *context, uint8_t page);
#ifdef SEAL_QP
    MediaProgress (*program_step)(void *context, uint16_t offset, uint64_t bits);
    MediaProgress (*erase_step)(void *context, uint8_t page);
#endif
} JournalMedia;

typedef struct {
    uint32_t magic;
    SealResult value;
    uint32_t crc;
} JournalEntry;

typedef enum { JOURNAL_IDLE, JOURNAL_WRITING, JOURNAL_ERASING, JOURNAL_DONE, JOURNAL_FAILED } JournalStep;

typedef struct {
    JournalMedia media;
    JournalEntry pending;
    uint32_t last_id;
    uint8_t recent[JOURNAL_KEEP];
    uint8_t recent_count;
    uint8_t page;
    uint8_t next_slot;
    uint8_t word;
    JournalStep step;
} SealJournal;

void journal_load(SealJournal *journal, JournalMedia media);
bool journal_begin(SealJournal *journal, const SealResult *result);
JournalStep journal_step(SealJournal *journal);
bool journal_at(const SealJournal *journal, uint8_t index, SealResult *result);

#endif
