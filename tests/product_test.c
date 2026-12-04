#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "journal.h"
#include "trial.h"

static const Bmp180Sample plateau = {104000, 230};

static SealTrial ready_trial(uint32_t begin)
{
    SealTrial trial = {0};
    for (uint32_t i = 3; i != 0; --i) {
        seal_trial_sample(&trial, begin - 100u*i, BMP180_OK, &plateau);
    }
    assert(trial.sensor_ready);
    return trial;
}

static SealTrial fill_trial(int32_t rate, uint16_t points, bool warm, bool spike, uint32_t begin)
{
    SealTrial trial = ready_trial(begin);
    assert(seal_trial_start(&trial, begin, 100));
    for (uint32_t i = 0; i < 20; ++i) {
        seal_trial_sample(&trial, begin + i*100u, BMP180_OK, &plateau);
    }
    seal_trial_time(&trial, begin + 1999u);
    assert(trial.state == SEAL_SETTLING);
    uint32_t hold = begin + 2000u;
    seal_trial_time(&trial, hold);
    assert(trial.state == SEAL_HOLD && trial.result.reference_pa == 104000 && trial.result.limit_pa_s == 100);
    for (uint16_t i = 0; i < points; ++i) {
        int32_t pressure = 104000 - rate*i/10;
        if (spike && (i == 38 || i == 39)) pressure += 600;
        Bmp180Sample point = {pressure, warm && i > 39 ? 236 : 230};
        seal_trial_sample(&trial, hold + i*100u, BMP180_OK, &point);
    }
    seal_trial_time(&trial, hold + 7999u);
    assert(trial.state == SEAL_HOLD);
    seal_trial_time(&trial, hold + 8000u);
    assert(trial.state == SEAL_IDLE && trial.result_pending && trial.result.samples == points);
    assert(trial.result_ms == begin + 10000u);
    return trial;
}

static void test_trials(void)
{
    const int32_t rates[] = {60, 100, 160, -40};
    for (unsigned i = 0; i < sizeof(rates) / sizeof(rates[0]); ++i) {
        SealTrial trial = fill_trial(rates[i], 80, false, false, UINT32_MAX - 650u);
        assert(trial.result.slope_pa_s == -rates[i]);
        assert(trial.result.residual_pa == 0);
        assert(trial.result.verdict == (rates[i] > 100 ? SEAL_FAIL : SEAL_PASS));
    }
    assert(fill_trial(60, 76, false, false, 500u).result.verdict == SEAL_PASS);
    assert(fill_trial(60, 75, false, false, 500u).result.reason == SEAL_TOO_FEW);
    assert(fill_trial(60, 80, true, false, 500u).result.reason == SEAL_TEMPERATURE);
    SealTrial spike = fill_trial(60, 80, false, true, 500u);
    assert(spike.result.reason == SEAL_RESIDUAL && spike.result.residual_pa > 30);

    SealTrial trial = ready_trial(1000);
    assert(seal_trial_start(&trial, 1000, 150));
    for (uint32_t i = 0; i < 9; ++i) {
        seal_trial_sample(&trial, 1010 + i*100, BMP180_OK, &plateau);
    }
    seal_trial_time(&trial, 3000);
    assert(trial.result.reason == SEAL_TOO_FEW && trial.result.verdict == SEAL_INVALID);
    trial.result_pending = false;
    assert(seal_trial_start(&trial, 3500, 150));
    assert(seal_trial_cancel(&trial, 3800) && trial.result.verdict == SEAL_CANCELLED);
    trial.result_pending = false;
    assert(seal_trial_start(&trial, 4000, 150));
    seal_trial_sample(&trial, 4100, BMP180_NACK, NULL);
    seal_trial_sample(&trial, 4200, BMP180_TIMEOUT, NULL);
    assert(trial.sensor_ready && !trial.result_pending);
    seal_trial_sample(&trial, 4300, BMP180_BAD_ID, NULL);
    assert(!trial.sensor_ready && trial.result.reason == SEAL_SENSOR && trial.result_ms == 4300);
    for (uint32_t i = 0; i < 2; ++i) {
        seal_trial_sample(&trial, 4400 + i*100, BMP180_OK, &plateau);
        assert(!trial.sensor_ready);
    }
    seal_trial_sample(&trial, 4600, BMP180_OK, &plateau);
    assert(trial.sensor_ready);
    puts("PASS settle count, 76/75 samples, +/- slopes, equality, temperature, residual, cancel, 3 errors and recovery, wrap");
}

typedef struct {
    uint8_t bytes[2 * JOURNAL_PAGE_BYTES];
    unsigned erase_count;
    bool fail_program;
    bool fail_erase;
    bool awaiting_media;
} FakeFlash;

static void read_flash(void *context, uint16_t offset, void *data, uint16_t length)
{
    FakeFlash *flash = context;
    assert((uint32_t)offset + length <= sizeof(flash->bytes));
    memcpy(data, flash->bytes + offset, length);
}

static bool program_flash(void *context, uint16_t offset, uint64_t bits)
{
    FakeFlash *flash = context;
    assert(offset % 8 == 0 && offset + sizeof(bits) <= sizeof(flash->bytes));
    if (flash->fail_program) return false;
    uint64_t erased;
    memcpy(&erased, flash->bytes + offset, sizeof(erased));
    assert(erased == UINT64_MAX);
    memcpy(flash->bytes + offset, &bits, sizeof(bits));
    return true;
}

static bool erase_flash(void *context, uint8_t page)
{
    FakeFlash *flash = context;
    assert(page < 2);
    if (flash->fail_erase) return false;
    ++flash->erase_count;
    memset(flash->bytes + (uint32_t)page * JOURNAL_PAGE_BYTES, 0xff, JOURNAL_PAGE_BYTES);
    return true;
}

static SealResult result_for(uint32_t id)
{
    return (SealResult){.id = id, .reference_pa = 104000, .slope_pa_s = -60,
        .residual_pa = 4, .samples = 80, .limit_pa_s = 100, .verdict = SEAL_PASS};
}

#ifdef SEAL_QP
static MediaProgress program_step(void *context, uint16_t offset, uint64_t bits)
{
    FakeFlash *flash = context;
    flash->awaiting_media = !flash->awaiting_media;
    if (flash->awaiting_media) return MEDIA_BUSY;
    return program_flash(context, offset, bits) ? MEDIA_DONE : MEDIA_FAILED;
}

static MediaProgress erase_step(void *context, uint8_t page)
{
    FakeFlash *flash = context;
    flash->awaiting_media = !flash->awaiting_media;
    if (flash->awaiting_media) return MEDIA_BUSY;
    return erase_flash(context, page) ? MEDIA_DONE : MEDIA_FAILED;
}
#endif

static JournalStep flash_operation(SealJournal *journal)
{
#ifdef SEAL_QP
    JournalStep before = journal->step;
    uint8_t word = journal->word;
    uint8_t slot = journal->next_slot;
    uint8_t page = journal->page;
    assert(journal_step(journal) == before);
    assert(journal->word == word && journal->next_slot == slot && journal->page == page);
#endif
    return journal_step(journal);
}

static void complete(SealJournal *journal, uint32_t id)
{
    SealResult value = result_for(id);
    assert(journal_begin(journal, &value));
    JournalStep step;
    do {
        step = flash_operation(journal);
    } while (step == JOURNAL_WRITING || step == JOURNAL_ERASING);
    assert(step == JOURNAL_DONE);
}

static void test_journal(void)
{
    FakeFlash flash = {0};
    memset(flash.bytes, 0xff, sizeof(flash.bytes));
    JournalMedia io = {.context = &flash, .read = read_flash, .program = program_flash, .erase = erase_flash};
#ifdef SEAL_QP
    io.program_step = program_step;
    io.erase_step = erase_step;
#endif
    SealJournal journal;
    journal_load(&journal, io);
    assert(journal.recent_count == 0);
    for (uint32_t id = 1; id <= 64; ++id) complete(&journal, id);
    SealResult next = result_for(65);
    flash.fail_erase = true;
    assert(journal_begin(&journal, &next) && flash_operation(&journal) == JOURNAL_FAILED);
    flash.fail_erase = false;
    journal_load(&journal, io);
    assert(journal.recent_count == 32 && journal.last_id == 64);
    for (uint32_t id = 65; id <= 137; ++id) complete(&journal, id);
    assert(flash.erase_count == 2);
    for (unsigned cutoff = 0; cutoff < 4; ++cutoff) {
        FakeFlash copy = flash;
        io.context = &copy;
        journal_load(&journal, io);
        assert(journal.last_id == 137 && journal.recent_count == 32);
        next = result_for(138);
        assert(journal_begin(&journal, &next));
        for (unsigned word = 0; word < cutoff; ++word) assert(flash_operation(&journal) == JOURNAL_WRITING);
        journal_load(&journal, io);
        assert(journal.last_id == 137 && journal.recent_count == 32);
        for (uint8_t i = 0; i < JOURNAL_KEEP; ++i) {
            SealResult record;
            assert(journal_at(&journal, i, &record));
            assert(record.id == 106u + i && record.samples == 80 && record.slope_pa_s == -60);
        }
        complete(&journal, 138);
        journal_load(&journal, io);
        assert(journal.last_id == 138);
    }
    io.context = &flash;
    journal_load(&journal, io);
    complete(&journal, 138);
    unsigned last = journal.recent[JOURNAL_KEEP - 1u];
    flash.bytes[last * JOURNAL_RECORD_BYTES + 10u] ^= 0x80u;
    journal_load(&journal, io);
    assert(journal.last_id == 137);
    flash.fail_program = true;
    next = result_for(139);
    assert(journal_begin(&journal, &next) && flash_operation(&journal) == JOURNAL_FAILED);
#ifdef SEAL_QP
    puts("PASS media busy leaves word, next slot and page unchanged");
#endif
    puts("PASS 137 results, two page rotations, last 32 in order, four interruption points, CRC rejection, erase and write errors");
}

int main(void)
{
    test_trials();
    test_journal();
    return 0;
}
