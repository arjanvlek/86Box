/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Tests for the host optical drive backend, with a simulated
 *          drive and clock, through cdrom_load() of the real core.
 *
 * Authors: Arjan Vlek,
 *          Claude (Opus 5.5)
 *
 *          Copyright 2026 Arjan Vlek.
 */
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <set>
#include <thread>
#include <vector>
extern "C" {
#include <86box/86box.h>
#include <86box/cdrom.h>
#include <86box/cdrom_ioctl_scsi.h>
#include <86box/cdrom_ioctl_toc.h>
}

namespace {
struct Answer {
    int      sent = 1, completed = 1, gone = 0;
    uint8_t  status = 0;
    uint32_t sense  = 0;  /* Key, ASC and ASCQ */
    int      received = -1; /* -1 = all bytes */
    uint32_t ms       = 1;
};

Answer
fault(const uint32_t sense, const uint32_t ms = 1)
{
    Answer a;

    a.status   = 2;
    a.sense    = sense;
    a.received = 0;
    a.ms       = ms;
    return a;
}

class SimDrive {
public:
    uint64_t              now = 1000;
    uint16_t              profile = 0x0008;
    std::vector<uint8_t>  full, normal;
    std::set<uint32_t>    bad;
    std::deque<Answer>    tur, reads, config, tocs; /* Used first, in this order. */
    std::vector<uint8_t>  opcodes;
    std::vector<uint32_t> lbas, timeouts;
    std::atomic<int>      active { 0 }, overlaps { 0 };
    std::atomic<int>      closed { 0 };
    int                   real_delay_ms = 0;

    SimDrive()
    {
        /* Track 1 is data from LBA 0, track 2 is audio from LBA 4350, the lead-out is at 8850. */
        const uint8_t e[5][11] = {
            { 1, 0x14, 0, 0xa0, 0, 0, 0, 0, 1, 0, 0 },
            { 1, 0x14, 0, 0xa1, 0, 0, 0, 0, 2, 0, 0 },
            { 1, 0x10, 0, 0xa2, 0, 0, 0, 0, 2, 0, 0 },
            { 1, 0x14, 0, 1,    0, 0, 0, 0, 0, 2, 0 },
            { 1, 0x10, 0, 2,    0, 0, 0, 0, 1, 0, 0 }
        };
        full = { 0, 57, 1, 1 };
        for (const auto &entry : e)
            full.insert(full.end(), entry, entry + 11);
        normal = {
            0, 26, 1, 2,
            0, 0x14, 1,    0, 0, 0, 2, 0,
            0, 0x10, 2,    0, 0, 1, 0, 0,
            0, 0x10, 0xaa, 0, 0, 2, 0, 0
        };
    }

    ioctl_transport_t transport()
    {
        ioctl_transport_t t = {};

        t.priv    = this;
        t.command = [](void *p, const uint8_t *cdb, int, uint8_t *data, uint32_t len, uint32_t timeout,
                       ioctl_cmd_result_t *res) {
            static_cast<SimDrive *>(p)->command(cdb, data, len, timeout, res);
        };
        t.now   = [](void *p) { return static_cast<SimDrive *>(p)->now; };
        t.sleep = [](void *p, uint32_t ms) { static_cast<SimDrive *>(p)->now += ms; };
        t.close = [](void *p) { static_cast<SimDrive *>(p)->closed++; };
        return t;
    }

private:
    static Answer next(std::deque<Answer> &list)
    {
        Answer a;

        if (!list.empty()) {
            a = list.front();
            list.pop_front();
        }
        return a;
    }

    void command(const uint8_t *cdb, uint8_t *data, const uint32_t len, const uint32_t timeout,
                 ioctl_cmd_result_t *res)
    {
        if (active++ != 0)
            overlaps++;
        if (real_delay_ms)
            std::this_thread::sleep_for(std::chrono::milliseconds(real_delay_ms));

        Answer               a;
        std::vector<uint8_t> out;

        opcodes.push_back(cdb[0]);
        timeouts.push_back(timeout);
        if (data != nullptr)
            EXPECT_EQ(reinterpret_cast<uintptr_t>(data) % 16, 0u);

        switch (cdb[0]) {
            case 0x00:
                a = next(tur);
                break;
            case 0x46:
                a   = next(config);
                out = { 0, 0, 0, 4, 0, 0, uint8_t(profile >> 8), uint8_t(profile) };
                break;
            case 0x43:
                a   = next(tocs);
                out = (cdb[2] == 2) ? full : normal;
                if (out.empty())
                    a = fault(0x052400);
                break;
            case 0xbe: {
                const uint32_t lba = (cdb[2] << 24) | (cdb[3] << 16) | (cdb[4] << 8) | cdb[5];

                lbas.push_back(lba);
                a = next(reads);
                if (bad.count(lba)) {
                    a          = fault(0x031105, 2400);
                    a.received = 1;
                }
                out.assign(2368, uint8_t(lba));
                /* Q: control 4 for data and 0 for audio, the track, and the LBA in byte 9. */
                std::fill(out.begin() + 2352, out.end(), 0);
                out[2352] = (lba < 4350) ? 0x41 : 0x01;
                out[2353] = (lba < 4350) ? 0x01 : 0x02;
                out[2361] = uint8_t(lba);
                break;
            }
            default:
                a = fault(0x052000);
                break;
        }

        if (a.ms > timeout) {
            a.ms   = timeout;
            a.sent = 0;
        }
        now += a.ms;

        uint32_t count = std::min<uint32_t>(len, uint32_t(out.size()));
        if (a.received >= 0)
            count = std::min<uint32_t>(count, uint32_t(a.received));
        if (count)
            std::memcpy(data, out.data(), count);

        res->sent      = a.sent;
        res->completed = a.completed;
        res->gone      = a.gone;
        res->status    = a.status;
        res->received  = count;
        res->sense[2]  = uint8_t(a.sense >> 16);
        res->sense[12] = uint8_t(a.sense >> 8);
        res->sense[13] = uint8_t(a.sense);
        active--;
    }
};

/* What the stand-in for the platform code connects to; null = no access to the drive. */
SimDrive                                *sim = nullptr;
std::function<void(cdrom_t *, void *)>   on_activate;
cdrom_ops_t                              hooked_ops;

class IoctlScsiTest : public ::testing::Test {
protected:
    cdrom_t *dev = &cdrom[0];
    SimDrive drive;
    uint8_t  buf[2448];

    void SetUp() override
    {
        std::memset(dev, 0x00, sizeof(cdrom_t));
        std::memset(buf, 0xee, sizeof(buf));
        dev->bus_type  = CDROM_BUS_ATAPI;
        dev->cd_status = CD_STATUS_EMPTY;
        sim            = &drive;
        on_activate    = nullptr;
    }

    void TearDown() override
    {
        if (dev->local != nullptr)
            cdrom_exit(0);
        std::memset(dev, 0x00, sizeof(cdrom_t));
    }

    void load()
    {
        ASSERT_EQ(cdrom_load(dev, "ioctl://optical/usb:1:2:3:Test", 1), 0);
        ASSERT_NE(dev->local, nullptr);
    }

    int read(const uint32_t lba) { return dev->ops->read_sector(dev->local, buf, lba); }

    bool empty() { return dev->ops->is_empty(dev->local) != 0; }

    bool isZero(const int from = 0, const int to = 2448)
    {
        return std::all_of(buf + from, buf + to, [](uint8_t b) { return b == 0; });
    }
};

TEST_F(IoctlScsiTest, LoadsMixedModeDisc)
{
    load();

    EXPECT_FALSE(empty());
    EXPECT_EQ(dev->cd_status, CD_STATUS_STOPPED);
    EXPECT_EQ(dev->cdrom_capacity, 8849u);
    EXPECT_STREQ(dev->image_path, "ioctl://optical/usb:1:2:3:Test");
    EXPECT_TRUE(dev->ops->has_audio(dev->local));
    EXPECT_TRUE(dev->ops->has_data(dev->local));
    EXPECT_EQ(dev->ops->get_track_type(dev->local, 5000), CD_TRACK_AUDIO);

    uint8_t rti[65536];
    int     num = 0;
    dev->ops->get_raw_track_info(dev->local, &num, rti);
    EXPECT_EQ(num, 5);
    EXPECT_EQ(std::memcmp(rti, drive.full.data() + 4, 55), 0);
}

TEST_F(IoctlScsiTest, ReadsSectorWithSubchannel)
{
    load();
    ASSERT_EQ(read(0x123), 1);

    for (int i = 0; i < 2352; i++)
        ASSERT_EQ(buf[i], 0x23) << i;
    /* 0x41: bits 6 and 0 are set. */
    EXPECT_EQ(buf[2352 + 0], 0x00);
    EXPECT_EQ(buf[2352 + 1], 0x40);
    EXPECT_EQ(buf[2352 + 7], 0x40);
    EXPECT_EQ(drive.lbas.back(), 0x123u);
}

TEST_F(IoctlScsiTest, CurrentPositionWritesOnlySubchannel)
{
    load();
    dev->seek_pos = 0x55;
    ASSERT_EQ(read(0xffffffff), 1);
    EXPECT_EQ(drive.lbas.back(), 0x55u);
    EXPECT_EQ(buf[0], 0xee);
    EXPECT_EQ(buf[2351], 0xee);
    EXPECT_EQ(buf[2353], 0x40);

    drive.bad = { 0x55 };
    EXPECT_EQ(read(0xffffffff), -1);
    EXPECT_EQ(buf[2351], 0xee);
    EXPECT_TRUE(isZero(2352));
}

TEST_F(IoctlScsiTest, UnreadableSectorIsAnErrorWithoutSecondAttempt)
{
    load();
    drive.bad          = { 100 };
    const auto start   = drive.now;
    const auto command = drive.opcodes.size();

    EXPECT_EQ(read(100), -1);
    EXPECT_TRUE(isZero());
    EXPECT_EQ(drive.opcodes.size(), command + 1);
    EXPECT_LE(drive.now - start, 7000u);

    /* The disc is still usable. */
    EXPECT_FALSE(empty());
    EXPECT_EQ(read(101), 1);
}

TEST_F(IoctlScsiTest, EachSuccessConditionIsNecessary)
{
    load();

    Answer a;
    a.sent = 0;
    drive.reads.push_back(a);
    EXPECT_EQ(read(1), -1) << "not sent";
    EXPECT_TRUE(isZero());

    a           = {};
    a.completed = 0;
    drive.reads.push_back(a);
    EXPECT_EQ(read(1), -1) << "not completed";
    EXPECT_TRUE(isZero());

    a        = {};
    a.status = 8;
    drive.reads.push_back(a);
    EXPECT_EQ(read(1), -1) << "status busy";
    EXPECT_TRUE(isZero());

    for (const int received : { 0, 1, 2352, 2367 }) {
        a          = {};
        a.received = received;
        drive.reads.push_back(a);
        EXPECT_EQ(read(1), -1) << received << " bytes";
        EXPECT_TRUE(isZero());
    }

    EXPECT_EQ(read(1), 1);
    EXPECT_FALSE(empty());
}

TEST_F(IoctlScsiTest, TriesAgainOnceAfterReset)
{
    load();
    drive.reads = { fault(0x062900) };
    EXPECT_EQ(read(1), 1);

    drive.reads = { fault(0x062900), fault(0x062900) };
    EXPECT_EQ(read(1), -1);
    EXPECT_FALSE(empty());
}

TEST_F(IoctlScsiTest, BothAttemptsStayInTheLimit)
{
    load();

    /* 4 seconds are used, so the second attempt gets 2 seconds. */
    Answer slow;
    slow.ms     = 60000;
    drive.reads = { fault(0x062900, 4000), slow };
    auto start  = drive.now;
    EXPECT_EQ(read(1), -1);
    EXPECT_EQ(drive.timeouts.back(), 2000u);
    EXPECT_EQ(drive.now - start, 6000u);

    /* Less than 1 second remains, so there is no second attempt. */
    drive.reads       = { fault(0x062900, 5500) };
    const auto before = drive.opcodes.size();
    start             = drive.now;
    EXPECT_EQ(read(1), -1);
    EXPECT_EQ(drive.opcodes.size(), before + 1);
    EXPECT_LE(drive.now - start, 6000u);
}

TEST_F(IoctlScsiTest, NoReadsAfterDiscChange)
{
    Answer gone;
    gone.sent = 0;
    gone.gone = 1;

    for (const Answer &a : { fault(0x062800), fault(0x023a00), gone }) {
        load();
        drive.reads = { a };
        EXPECT_EQ(read(1), 0);
        EXPECT_TRUE(isZero());
        EXPECT_TRUE(empty());

        /* Data from a new disc must not be combined with the old table of contents. */
        const auto before = drive.opcodes.size();
        EXPECT_EQ(read(2), 0);
        EXPECT_EQ(drive.opcodes.size(), before);
        cdrom_exit(0);
    }
}

TEST_F(IoctlScsiTest, EmptyDriveStaysSelected)
{
    drive.tur = { fault(0x023a00) };
    load();
    EXPECT_TRUE(empty());
    EXPECT_EQ(dev->cd_status, CD_STATUS_EMPTY);
    EXPECT_STREQ(dev->image_path, "ioctl://optical/usb:1:2:3:Test");
    EXPECT_EQ(read(1), 0);
    EXPECT_TRUE(drive.lbas.empty());

    cdrom_exit(0);
    EXPECT_EQ(drive.closed, 1);
}

TEST_F(IoctlScsiTest, UnavailableDriveStaysSelected)
{
    sim = nullptr;
    load();
    EXPECT_TRUE(empty());
    EXPECT_EQ(dev->cd_status, CD_STATUS_EMPTY);
    EXPECT_STREQ(dev->image_path, "ioctl://optical/usb:1:2:3:Test");
    EXPECT_EQ(read(1), 0);
    EXPECT_TRUE(isZero());
    EXPECT_EQ(dev->ops->get_last_block(dev->local), 0u);
    cdrom_exit(0);
    EXPECT_EQ(dev->local, nullptr);
}

TEST_F(IoctlScsiTest, AcceptsReportsFromTheConnection)
{
    /* Taking the drive can cause a reset report and a disc change report. */
    drive.tur    = { fault(0x062900), fault(0x062800) };
    drive.config = { fault(0x062900) };
    drive.tocs   = { fault(0x062800) };
    load();
    EXPECT_FALSE(empty());
}

TEST_F(IoctlScsiTest, WaitsForTheDiscToStart)
{
    for (int i = 0; i < 32; i++)
        drive.tur.push_back(fault(0x020401));
    load();
    EXPECT_FALSE(empty());
    cdrom_exit(0);

    /* But not without a limit. */
    for (int i = 0; i < 1000; i++)
        drive.tur.push_back(fault(0x020401));
    const auto start = drive.now;
    load();
    EXPECT_TRUE(empty());
    EXPECT_LE(drive.now - start, 16000u);
}

TEST_F(IoctlScsiTest, UsesNormalTocIfThereIsNoFullToc)
{
    drive.full.clear();
    load();
    EXPECT_FALSE(empty());
    EXPECT_EQ(dev->cdrom_capacity, 8849u);
    cdrom_exit(0);

    /* A short transfer of the full format is not usable either. */
    SimDrive other;
    Answer   cut;
    cut.received = 40;
    other.tocs   = { cut };
    sim          = &other;
    load();
    EXPECT_FALSE(empty());
    EXPECT_EQ(std::count(other.opcodes.begin(), other.opcodes.end(), 0x43), 2);
    cdrom_exit(0);
}

TEST_F(IoctlScsiTest, UnreadableOrUnsupportedDiscIsEmpty)
{
    drive.full.clear();
    drive.normal.clear();
    load();
    EXPECT_TRUE(empty());
    EXPECT_EQ(dev->cd_status, CD_STATUS_EMPTY);
    cdrom_exit(0);

    SimDrive dvd;
    dvd.profile = 0x0010;
    sim         = &dvd;
    load();
    EXPECT_TRUE(empty());
    cdrom_exit(0);

    /* An old drive without GET CONFIGURATION is a CD drive. */
    SimDrive old;
    old.config = { fault(0x052000) };
    sim        = &old;
    load();
    EXPECT_FALSE(empty());
    cdrom_exit(0);
}

TEST_F(IoctlScsiTest, ActivatesAfterTheLoadIsComplete)
{
    int calls   = 0;
    on_activate = [&](cdrom_t *d, void *local) {
        calls++;
        EXPECT_EQ(d->local, local);
        EXPECT_EQ(d->cd_status, CD_STATUS_STOPPED);
        EXPECT_EQ(d->cdrom_capacity, 8849u);
    };
    load();
    EXPECT_EQ(calls, 1);
}

TEST_F(IoctlScsiTest, AudioContinuesAfterUnreadableSector)
{
    load();
    drive.bad      = { 5001 };
    dev->cd_status = CD_STATUS_PLAYING;
    dev->seek_pos  = 5000;
    dev->cd_end    = 5010;
    dev->sound_on  = 1;

    std::vector<int16_t> out(3 * 2352 / 2);
    cdrom_audio_callback(dev, out.data(), int(out.size()));

    EXPECT_EQ(dev->cd_status, CD_STATUS_PLAYING);
    EXPECT_EQ(dev->seek_pos, 5003u);
    EXPECT_NE(out[0], 0);
    EXPECT_EQ(out[2352 / 2], 0);
    EXPECT_NE(out[2352], 0);

    /* With no disc, the playback stops. */
    drive.reads = { fault(0x023a00) };
    cdrom_audio_callback(dev, out.data(), int(out.size()));
    EXPECT_EQ(dev->cd_status, CD_STATUS_STOPPED);
}

TEST_F(IoctlScsiTest, SendsOneCommandAtATime)
{
    load();
    drive.real_delay_ms = 1;

    const auto reader = [&](const uint32_t first) {
        uint8_t data[2448];

        for (uint32_t i = 0; i < 100; i++) {
            ASSERT_EQ(dev->ops->read_sector(dev->local, data, first + i), 1);
            ASSERT_EQ(data[0], uint8_t(first + i));
        }
    };
    std::thread audio(reader, 5000);
    reader(0);
    audio.join();
    EXPECT_EQ(drive.overlaps, 0);
}

TEST_F(IoctlScsiTest, CloseWaitsForAnActiveRead)
{
    load();
    drive.real_delay_ms = 100;

    const cdrom_ops_t *ops   = dev->ops;
    void              *local = dev->local;
    std::atomic<int>   result { 99 };
    std::thread        audio([&] { uint8_t data[2448]; result = ops->read_sector(local, data, 5000); });

    while (drive.active == 0)
        std::this_thread::yield();
    cdrom_exit(0);
    EXPECT_EQ(drive.active, 0);
    EXPECT_EQ(drive.closed, 1);
    audio.join();
    EXPECT_EQ(result, 1);
}
} // namespace

extern "C" {
uint64_t TIMER_USEC = 1;
uint64_t tsc        = 0;

void *
image_open(cdrom_t *dev, const char *)
{
    void *local;

    if (sim != nullptr) {
        const ioctl_transport_t t = sim->transport();
        local                     = ioctl_scsi_open(dev, &t);
    } else
        local = ioctl_scsi_open(dev, nullptr);

    if ((local != nullptr) && on_activate) {
        hooked_ops          = *dev->ops;
        hooked_ops.activate = [](void *l) { on_activate(&cdrom[0], l); };
        dev->ops            = &hooked_ops;
    }
    return local;
}

void *wimage_open(void *, const char *, int) { return nullptr; }
void  log_close(void *) {}
void  log_fatal(void *, const char *, ...) { std::abort(); }
void *log_open(const char *) { return nullptr; }
void  log_out(void *, const char *, va_list) {}
void  pclog(const char *, ...) {}
void  ui_sb_update_icon(int, int) {}
void  ui_sb_update_icon_write(int, int) {}
}
