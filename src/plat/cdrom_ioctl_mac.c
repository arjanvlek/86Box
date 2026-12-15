/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          macOS host optical drive support: finds the drives, takes
 *          exclusive access and sends SCSI commands.
 *
 * Authors: Arjan Vlek,
 *          Claude (Opus 5.5)
 *
 *          Copyright 2026 Arjan Vlek.
 */
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <CoreFoundation/CoreFoundation.h>
#include <DiskArbitration/DiskArbitration.h>
#include <IOKit/IOCFPlugIn.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/scsi/SCSITaskLib.h>
#include <IOKit/storage/IOBDMedia.h>
#include <IOKit/storage/IOCDBlockStorageDevice.h>
#include <IOKit/storage/IOCDMedia.h>
#include <IOKit/storage/IODVDMedia.h>
#include <IOKit/storage/IOStorageDeviceCharacteristics.h>
#define HAVE_STDARG_H
#include <86box/86box.h>
#include <86box/cdrom.h>
#include <86box/plat_cdrom_ioctl.h>
#include <86box/plat_unused.h>
#include <86box/cdrom_ioctl_scsi.h>
#include <86box/cdrom_ioctl_toc.h>

#define MAX_DRIVES      16
#define UNMOUNT_TIMEOUT 10 /* Seconds */

typedef struct host_drive_t {
    io_service_t     service;
    uint64_t         entry_id;
    ioctl_drive_id_t id;
} host_drive_t;

typedef struct mac_drive_t {
    IOCFPlugInInterface     **plugin;
    MMCDeviceInterface      **mmc;
    SCSITaskDeviceInterface **device;
    SCSITaskInterface       **task;
    int                       exclusive;
} mac_drive_t;

/* Drive search */
static void
get_string(const void *value, char *dst, const size_t len)
{
    dst[0] = '\0';

    if (value == NULL)
        return;

    if (CFGetTypeID(value) == CFStringGetTypeID()) {
        if (!CFStringGetCString((CFStringRef) value, dst, (CFIndex) len, kCFStringEncodingUTF8))
            dst[0] = '\0';
    } else if (CFGetTypeID(value) == CFNumberGetTypeID()) {
        int number = 0;

        CFNumberGetValue((CFNumberRef) value, kCFNumberIntType, &number);
        snprintf(dst, len, "%i", number);
    }

    ioctl_id_trim(dst);
}

static void
get_property(const io_service_t service, CFStringRef key, char *dst, const size_t len)
{
    CFTypeRef value = IORegistryEntryCreateCFProperty(service, key, kCFAllocatorDefault, 0);

    get_string(value, dst, len);
    if (value != NULL)
        CFRelease(value);
}

/* The nearest USB device above the drive, or 0. The caller releases it. */
static io_service_t
find_usb_parent(const io_service_t service)
{
    io_service_t current = service;

    IOObjectRetain(current);
    while ((current != 0) && !IOObjectConformsTo(current, "IOUSBHostDevice")) {
        io_service_t parent = 0;

        if (IORegistryEntryGetParentEntry(current, kIOServicePlane, &parent) != KERN_SUCCESS)
            parent = 0;
        IOObjectRelease(current);
        current = parent;
    }

    return current;
}

static void
get_drive_id(const io_service_t service, ioctl_drive_id_t *id)
{
    char            vendor[64]  = { 0 };
    char            product[64] = { 0 };
    char            serial[128] = { 0 };
    CFDictionaryRef info        = IORegistryEntryCreateCFProperty(service,
                                                                  CFSTR(kIOPropertyDeviceCharacteristicsKey),
                                                                  kCFAllocatorDefault, 0);
    io_service_t    usb         = find_usb_parent(service);

    memset(id, 0x00, sizeof(ioctl_drive_id_t));
    id->instance = 1;

    if (info != NULL) {
        if (CFGetTypeID(info) == CFDictionaryGetTypeID()) {
            get_string(CFDictionaryGetValue(info, CFSTR(kIOPropertyVendorNameKey)), vendor, sizeof(vendor));
            get_string(CFDictionaryGetValue(info, CFSTR(kIOPropertyProductNameKey)), product, sizeof(product));
            get_string(CFDictionaryGetValue(info, CFSTR(kIOPropertyProductSerialNumberKey)), serial, sizeof(serial));
        }
        CFRelease(info);
    }

    snprintf(id->name, sizeof(id->name), "%s %s", vendor, product);
    ioctl_id_trim(id->name);
    if (id->name[0] == '\0')
        snprintf(id->name, sizeof(id->name), "CD/DVD");

    if (usb != 0) {
        id->is_usb = 1;
        get_property(usb, CFSTR("idVendor"), id->id1, sizeof(id->id1));
        get_property(usb, CFSTR("idProduct"), id->id2, sizeof(id->id2));
        get_property(usb, CFSTR("USB Serial Number"), id->serial, sizeof(id->serial));
        IOObjectRelease(usb);
    } else {
        snprintf(id->id1, sizeof(id->id1), "%s", vendor);
        snprintf(id->id2, sizeof(id->id2), "%s", product);
        snprintf(id->serial, sizeof(id->serial), "%s", serial);
    }
}

static int
compare_drives(const void *a, const void *b)
{
    const uint64_t id_a = ((const host_drive_t *) a)->entry_id;
    const uint64_t id_b = ((const host_drive_t *) b)->entry_id;

    return (id_a > id_b) - (id_a < id_b);
}

/* List the connected drives. The caller releases the services. */
static int
find_drives(host_drive_t *drives)
{
    io_iterator_t it  = 0;
    io_service_t  service;
    int           num = 0;

    if (IOServiceGetMatchingServices(MACH_PORT_NULL, IOServiceMatching(kIOCDBlockStorageDeviceClass),
                                     &it) != KERN_SUCCESS)
        return 0;

    while ((service = IOIteratorNext(it)) != 0) {
        if ((num == MAX_DRIVES) ||
            (IORegistryEntryGetRegistryEntryID(service, &drives[num].entry_id) != KERN_SUCCESS)) {
            IOObjectRelease(service);
            continue;
        }

        drives[num].service = service;
        get_drive_id(service, &drives[num].id);
        num++;
    }
    IOObjectRelease(it);

    /* Number identical drives in a fixed order. */
    qsort(drives, num, sizeof(host_drive_t), compare_drives);
    for (int i = 1; i < num; i++)
        for (int j = 0; j < i; j++)
            if (ioctl_id_equal(&drives[i].id, &drives[j].id, 0))
                drives[i].id.instance++;

    return num;
}

/* The service of the drive with this path, or 0. The caller releases it. */
static io_service_t
find_drive(const char *path)
{
    host_drive_t     drives[MAX_DRIVES];
    ioctl_drive_id_t id;
    io_service_t     ret = 0;

    if (!ioctl_id_decode(path, &id))
        return 0;

    const int num = find_drives(drives);

    for (int i = 0; i < num; i++) {
        if ((ret == 0) && ioctl_id_equal(&drives[i].id, &id, 1))
            ret = drives[i].service;
        else
            IOObjectRelease(drives[i].service);
    }

    return ret;
}

int
ioctl_get_host_drives(ioctl_host_drive_t *list, const int max)
{
    host_drive_t drives[MAX_DRIVES];
    const int    num = find_drives(drives);
    int          ret = 0;

    for (int i = 0; i < num; i++) {
        if ((ret < max) && ioctl_id_encode(&drives[i].id, list[ret].path, sizeof(list[ret].path))) {
            snprintf(list[ret].name, sizeof(list[ret].name), "%s", drives[i].id.name);
            ret++;
        }
        IOObjectRelease(drives[i].service);
    }

    return ret;
}

void
ioctl_get_drive_name(const char *path, char *name, const size_t len)
{
    ioctl_drive_id_t id;

    if (ioctl_id_decode(path, &id) && (id.name[0] != '\0'))
        snprintf(name, len, "%s", id.name);
    else
        snprintf(name, len, "CD/DVD");
}

/*
 * Unmount
 *
 * The time limit does not cancel a request, so its callback can come after the caller
 * stopped waiting. The caller and each request thus hold their own reference.
 */
enum {
    UNMOUNT_WAITING = 0,
    UNMOUNT_DONE,
    UNMOUNT_ABANDONED
};

typedef struct unmount_t {
    atomic_int           refs;
    atomic_int           state;
    DASessionRef         session;
    DADiskRef            disk;
    dispatch_queue_t     queue;
    dispatch_semaphore_t done;
    DAReturn             result;
} unmount_t;

static void
unmount_release(unmount_t *um)
{
    if (atomic_fetch_sub(&um->refs, 1) != 1)
        return;

    if (um->session != NULL) {
        DASessionSetDispatchQueue(um->session, NULL);
        CFRelease(um->session);
    }
    if (um->disk != NULL)
        CFRelease(um->disk);
    if (um->queue != NULL)
        dispatch_release(um->queue);
    if (um->done != NULL)
        dispatch_release(um->done);
    free(um);
}

static void
mount_callback(UNUSED(DADiskRef disk), UNUSED(DADissenterRef dissenter), void *context)
{
    unmount_release((unmount_t *) context);
}

/* Give the disc back to macOS. */
static void
unmount_undo(unmount_t *um)
{
    atomic_fetch_add(&um->refs, 1);
    DADiskMount(um->disk, NULL, kDADiskMountOptionWhole, mount_callback, um);
}

static void
unmount_callback(UNUSED(DADiskRef disk), DADissenterRef dissenter, void *context)
{
    unmount_t *um = (unmount_t *) context;

    um->result = (dissenter == NULL) ? kDAReturnSuccess : DADissenterGetStatus(dissenter);

    if (atomic_exchange(&um->state, UNMOUNT_DONE) == UNMOUNT_WAITING)
        dispatch_semaphore_signal(um->done);
    else if (um->result == kDAReturnSuccess)
        unmount_undo(um);

    unmount_release(um);
}

/* The disc in the drive, or 0. The caller releases it. */
static io_service_t
find_media(const io_service_t drive)
{
    io_iterator_t it  = 0;
    io_service_t  ret = 0;
    io_service_t  service;

    if (IORegistryEntryCreateIterator(drive, kIOServicePlane, kIORegistryIterateRecursively, &it) != KERN_SUCCESS)
        return 0;

    while ((service = IOIteratorNext(it)) != 0) {
        if ((ret == 0) && (IOObjectConformsTo(service, kIOCDMediaClass) ||
                           IOObjectConformsTo(service, kIODVDMediaClass) ||
                           IOObjectConformsTo(service, kIOBDMediaClass)))
            ret = service;
        else
            IOObjectRelease(service);
    }
    IOObjectRelease(it);

    return ret;
}

/*
 * Unmount all volumes of the disc. Return 0 if this is not possible. On success, *ret
 * is NULL if there was nothing to unmount. Otherwise the caller releases it.
 */
static int
unmount_disc(const io_service_t drive, unmount_t **ret)
{
    const io_service_t media = find_media(drive);

    *ret = NULL;
    if (media == 0)
        return 1;

    unmount_t *um = (unmount_t *) calloc(1, sizeof(unmount_t));

    if (um == NULL) {
        IOObjectRelease(media);
        return 0;
    }

    atomic_init(&um->refs, 1);
    atomic_init(&um->state, UNMOUNT_WAITING);
    um->queue   = dispatch_queue_create("net.86box.cdrom.unmount", DISPATCH_QUEUE_SERIAL);
    um->done    = dispatch_semaphore_create(0);
    um->session = DASessionCreate(kCFAllocatorDefault);
    if (um->session != NULL)
        um->disk = DADiskCreateFromIOMedia(kCFAllocatorDefault, um->session, media);
    IOObjectRelease(media);

    if ((um->queue == NULL) || (um->done == NULL) || (um->disk == NULL)) {
        unmount_release(um);
        return 0;
    }

    DASessionSetDispatchQueue(um->session, um->queue);

    atomic_fetch_add(&um->refs, 1);
    DADiskUnmount(um->disk, kDADiskUnmountOptionWhole, unmount_callback, um);

    if ((dispatch_semaphore_wait(um->done, dispatch_time(DISPATCH_TIME_NOW, UNMOUNT_TIMEOUT * NSEC_PER_SEC)) != 0) &&
        (atomic_exchange(&um->state, UNMOUNT_ABANDONED) == UNMOUNT_WAITING)) {
        pclog("CD-ROM: macOS did not unmount the disc in %i seconds\n", UNMOUNT_TIMEOUT);
        unmount_release(um);
        return 0;
    }

    if (um->result == kDAReturnSuccess) {
        *ret = um;
        return 1;
    }

    const DAReturn result = um->result;

    /* A refusal of one volume does not stop the unmount of the others, so undo these. */
    if (result != kDAReturnNotMounted)
        unmount_undo(um);

    unmount_release(um);
    if (result == kDAReturnNotMounted)
        return 1;

    pclog("CD-ROM: the disc is in use, unmount error %08X\n", (unsigned) result);
    return 0;
}

/* SCSI commands */
static void
mac_command(void *priv, const uint8_t *cdb, const int cdb_len, uint8_t *data, const uint32_t len,
            const uint32_t timeout_ms, ioctl_cmd_result_t *res)
{
    const mac_drive_t  *drive    = (const mac_drive_t *) priv;
    SCSITaskInterface **task     = drive->task;
    SCSITaskSGElement   range    = { 0 };
    SCSI_Sense_Data     sense    = { 0 };
    SCSITaskStatus      status   = kSCSITaskStatus_No_Status;
    SCSIServiceResponse response = kSCSIServiceResponse_SERVICE_DELIVERY_OR_TARGET_FAILURE;
    UInt64              received = 0;
    UInt8               command[16];

    memcpy(command, cdb, cdb_len);
    range.address = (mach_vm_address_t) (uintptr_t) data;
    range.length  = len;

    (*task)->ResetForNewTask(task);
    (*task)->SetCommandDescriptorBlock(task, command, (UInt8) cdb_len);
    (*task)->SetScatterGatherEntries(task, (len > 0) ? &range : NULL, (len > 0) ? 1 : 0, len,
                                     (len > 0) ? kSCSIDataTransfer_FromTargetToInitiator :
                                                 kSCSIDataTransfer_NoDataTransfer);
    (*task)->SetTimeoutDuration(task, timeout_ms);

    const IOReturn result = (*task)->ExecuteTaskSync(task, &sense, &status, &received);

    (*task)->GetSCSIServiceResponse(task, &response);

    res->sent      = (result == kIOReturnSuccess);
    res->completed = (response == kSCSIServiceResponse_TASK_COMPLETE);
    res->gone      = (result == kIOReturnNoDevice) || (result == kIOReturnNotAttached) ||
                     (result == (IOReturn) MACH_SEND_INVALID_DEST);
    res->status    = (uint8_t) status;
    res->received  = (received > len) ? len : (uint32_t) received;
    memcpy(res->sense, &sense, sizeof(res->sense));
}

static uint64_t
mac_now(UNUSED(void *priv))
{
    return clock_gettime_nsec_np(CLOCK_MONOTONIC_RAW) / NSEC_PER_MSEC;
}

static void
mac_sleep(UNUSED(void *priv), const uint32_t ms)
{
    usleep(ms * 1000);
}

/* Also used after a partial failure, so each part is optional. */
static void
mac_close(void *priv)
{
    mac_drive_t *drive = (mac_drive_t *) priv;

    if (drive->task != NULL)
        (*drive->task)->Release(drive->task);
    if (drive->device != NULL) {
        if (drive->exclusive)
            (*drive->device)->ReleaseExclusiveAccess(drive->device);
        (*drive->device)->Release(drive->device);
    }
    if (drive->mmc != NULL)
        (*drive->mmc)->Release(drive->mmc);
    if (drive->plugin != NULL)
        IODestroyPlugInInterface(drive->plugin);

    free(drive);
}

static IOReturn
take_drive(const io_service_t service, mac_drive_t *drive)
{
    SInt32   score  = 0;
    IOReturn result = IOCreatePlugInInterfaceForService(service, kIOMMCDeviceUserClientTypeID,
                                                        kIOCFPlugInInterfaceID, &drive->plugin, &score);

    if (result != kIOReturnSuccess)
        return result;
    if (drive->plugin == NULL)
        return kIOReturnNoResources;

    if (((*drive->plugin)->QueryInterface(drive->plugin, CFUUIDGetUUIDBytes(kIOMMCDeviceInterfaceID),
                                          (LPVOID *) &drive->mmc) != S_OK) || (drive->mmc == NULL))
        return kIOReturnUnsupported;

    drive->device = (*drive->mmc)->GetSCSITaskDeviceInterface(drive->mmc);
    if (drive->device == NULL)
        return kIOReturnUnsupported;

    result = (*drive->device)->ObtainExclusiveAccess(drive->device);
    if (result != kIOReturnSuccess)
        return result;
    drive->exclusive = 1;

    drive->task = (*drive->device)->CreateSCSITask(drive->device);

    return (drive->task != NULL) ? kIOReturnSuccess : kIOReturnNoResources;
}

static mac_drive_t *
connect_drive(const char *path)
{
    const io_service_t service = find_drive(path);
    unmount_t         *um      = NULL;
    mac_drive_t       *drive   = NULL;

    if (service == 0) {
        pclog("CD-ROM: host drive \"%s\" is not connected\n", path);
        return NULL;
    }

    if (unmount_disc(service, &um)) {
        drive = (mac_drive_t *) calloc(1, sizeof(mac_drive_t));

        if (drive != NULL) {
            const IOReturn result = take_drive(service, drive);

            if (result != kIOReturnSuccess) {
                pclog("CD-ROM: no exclusive access to the host drive, error %08X\n", (unsigned) result);
                mac_close(drive);
                drive = NULL;
            }
        }

        if (um != NULL) {
            if (drive == NULL)
                unmount_undo(um);
            unmount_release(um);
        }
    }

    IOObjectRelease(service);

    return drive;
}

void *
ioctl_open(cdrom_t *dev, const char *drv)
{
    mac_drive_t *drive = connect_drive(drv);

    if (drive == NULL)
        return ioctl_scsi_open(dev, NULL);

    const ioctl_transport_t transport = {
        .priv    = drive,
        .command = mac_command,
        .now     = mac_now,
        .sleep   = mac_sleep,
        .close   = mac_close
    };

    return ioctl_scsi_open(dev, &transport);
}
