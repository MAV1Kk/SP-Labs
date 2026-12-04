#include "journal.h"

#include <stddef.h>
#include <string.h>

#define SEAL_ENTRY_MAGIC UINT32_C(0x534c5031)
#define SLOTS_PER_PAGE (JOURNAL_PAGE_BYTES / JOURNAL_RECORD_BYTES)

_Static_assert(sizeof(JournalEntry) == JOURNAL_RECORD_BYTES, "Flash record layout");

static uint32_t crc32(const void *data, size_t length)
{
    const uint8_t *bytes = data;
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < length; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8u; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1u) ? UINT32_C(0xedb88320) : 0u);
        }
    }
    return ~crc;
}

static void read_entry(const SealJournal *journal, uint8_t slot, JournalEntry *entry)
{
    journal->media.read(journal->media.context, slot * JOURNAL_RECORD_BYTES, entry, sizeof(*entry));
}

static bool valid(const JournalEntry *entry)
{
    return entry->magic == SEAL_ENTRY_MAGIC && entry->value.verdict >= SEAL_PASS &&
           entry->value.verdict <= SEAL_CANCELLED && entry->crc == crc32(entry, offsetof(JournalEntry, crc));
}

static bool seq_after(uint32_t a, uint32_t b)
{
    uint32_t distance = a - b;
    return distance != 0 && distance < UINT32_C(0x80000000);
}

static void insert_recent(SealJournal *journal, uint8_t slot, uint32_t id)
{
    uint8_t position = journal->recent_count;
    while (position != 0) {
        JournalEntry older;
        read_entry(journal, journal->recent[position - 1], &older);
        if (!seq_after(older.value.id, id)) break;
        --position;
    }
    if (journal->recent_count == JOURNAL_KEEP) {
        if (position == 0) return;
        memmove(journal->recent, journal->recent + 1, JOURNAL_KEEP - 1u);
        --journal->recent_count;
        --position;
    }
    memmove(journal->recent + position + 1, journal->recent + position, journal->recent_count - position);
    journal->recent[position] = slot;
    ++journal->recent_count;
}

void journal_load(SealJournal *journal, JournalMedia media)
{
    *journal = (SealJournal){.media = media};
    uint8_t used[2] = {0};
    for (uint16_t slot = 0; slot < JOURNAL_TOTAL_SLOTS; ++slot) {
        JournalEntry entry;
        read_entry(journal, (uint8_t)slot, &entry);
        const uint8_t *bytes = (const uint8_t *)&entry;
        bool erased = true;
        for (unsigned i = 0; i < sizeof(entry); ++i) {
            if (bytes[i] != UINT8_MAX) { erased = false; break; }
        }
        if (erased) continue;
        uint8_t page = (uint8_t)(slot / SLOTS_PER_PAGE);
        used[page] = (uint8_t)(slot % SLOTS_PER_PAGE + 1u);
        if (valid(&entry)) {
            if (journal->recent_count == 0 || seq_after(entry.value.id, journal->last_id)) {
                journal->last_id = entry.value.id;
                journal->page = page;
            }
            insert_recent(journal, (uint8_t)slot, entry.value.id);
        }
    }
    if (journal->recent_count == 0 && used[0] == SLOTS_PER_PAGE && used[1] < SLOTS_PER_PAGE) {
        journal->page = 1u;
    }
    journal->next_slot = used[journal->page];
}

bool journal_begin(SealJournal *journal, const SealResult *result)
{
    if (journal->step == JOURNAL_WRITING || journal->step == JOURNAL_ERASING) return false;
    memset(&journal->pending, 0, sizeof(journal->pending));
    journal->pending.magic = SEAL_ENTRY_MAGIC;
    /* Assign the semantic fields while leaving object padding deterministic. */
    journal->pending.value.id = result->id;
    journal->pending.value.reference_pa = result->reference_pa;
    journal->pending.value.slope_pa_s = result->slope_pa_s;
    journal->pending.value.residual_pa = result->residual_pa;
    journal->pending.value.samples = result->samples;
    journal->pending.value.temperature_dC = result->temperature_dC;
    journal->pending.value.limit_pa_s = result->limit_pa_s;
    journal->pending.value.verdict = result->verdict;
    journal->pending.value.reason = result->reason;
    journal->pending.crc = crc32(&journal->pending, offsetof(JournalEntry, crc));
    journal->word = 0u;
    journal->step = journal->next_slot == SLOTS_PER_PAGE ? JOURNAL_ERASING : JOURNAL_WRITING;
    return true;
}

JournalStep journal_step(SealJournal *journal)
{
    if (journal->step == JOURNAL_ERASING) {
        uint8_t next_page = journal->page ^ 1u;
#ifdef SEAL_QP
        MediaProgress progress = journal->media.erase_step(journal->media.context, next_page);
        if (progress == MEDIA_BUSY) return JOURNAL_ERASING;
        if (progress != MEDIA_DONE) {
#else
        if (!journal->media.erase(journal->media.context, next_page)) {
#endif
            return journal->step = JOURNAL_FAILED;
        }
        journal->page = next_page;
        journal->next_slot = 0;
        return journal->step = JOURNAL_WRITING;
    }
    if (journal->step != JOURNAL_WRITING) return journal->step;

    uint8_t slot = (uint8_t)(journal->page * SLOTS_PER_PAGE + journal->next_slot);
    uint8_t word_offset = journal->word * sizeof(uint64_t);
    uint16_t address = slot * JOURNAL_RECORD_BYTES + word_offset;
    uint64_t word;
    memcpy(&word, (const uint8_t *)&journal->pending + word_offset, sizeof(word));
#ifdef SEAL_QP
    MediaProgress progress = journal->media.program_step(journal->media.context, address, word);
    if (progress == MEDIA_BUSY) return JOURNAL_WRITING;
    if (progress != MEDIA_DONE) {
#else
    if (!journal->media.program(journal->media.context, address, word)) {
#endif
        ++journal->next_slot;
        return journal->step = JOURNAL_FAILED;
    }
    if (++journal->word == JOURNAL_RECORD_BYTES / sizeof(word)) {
        JournalEntry read_back;
        read_entry(journal, slot, &read_back);
        ++journal->next_slot;
        if (!valid(&read_back) || memcmp(&journal->pending, &read_back, sizeof(read_back)) != 0) {
            return journal->step = JOURNAL_FAILED;
        }
        journal->last_id = read_back.value.id;
        insert_recent(journal, slot, read_back.value.id);
        return journal->step = JOURNAL_DONE;
    }
    return journal->step;
}

bool journal_at(const SealJournal *journal, uint8_t index, SealResult *result)
{
    if (index >= journal->recent_count) return false;
    JournalEntry entry;
    read_entry(journal, journal->recent[index], &entry);
    if (!valid(&entry)) return false;
    *result = entry.value;
    return true;
}
