/* FatFs R0.12c configuration, based on ST's ffconf_template.h. Values that differ from the template are marked SRH.
 * The card is read-only to the firmware; 8.3 names only.
 */
#ifndef _FFCONF
#define _FFCONF 68300   /* Revision ID -- must match ff.h's _FATFS */

/* Function configurations */
#define _FS_READONLY    1   /* SRH: read-only -- no write / create / delete code at all */
#define _FS_MINIMIZE    1   /* SRH: drops f_stat, f_getfree, f_unlink, f_mkdir, f_truncate, f_rename (keeps f_lseek,
                               the directory functions) */
#define _USE_STRFUNC    0
#define _USE_FIND       0
#define _USE_MKFS       0   /* SRH: no formatting on the target */
#define _USE_FASTSEEK   0   /* SRH: off for now (assets are read sequentially) */
#define _USE_EXPAND     0
#define _USE_CHMOD      0
#define _USE_LABEL      0
#define _USE_FORWARD    0

/* Locale and namespace */
#define _CODE_PAGE      437 /* SRH: US; only upper-cases 8.3 names with _USE_LFN 0 */
#define _USE_LFN        0   /* SRH: 8.3 names only -- no LFN buffer, no malloc, no Unicode tables */
#define _MAX_LFN        255
#define _LFN_UNICODE    0
#define _STRF_ENCODE    3
#define _FS_RPATH       0

/* Drive / volume */
#define _VOLUMES        1   /* SRH: the microSD only */
#define _STR_VOLUME_ID  0
#define _VOLUME_STRS    "SD"
#define _MULTI_PARTITION 0  /* first FAT partition (or a superfloppy) */
#define _MIN_SS         512
#define _MAX_SS         512
#define _USE_TRIM       0
#define _FS_NOFSINFO    0

/* System */
#define _FS_TINY        1   /* SRH: a file shares the volume's sector window (no 512 B buffer per FIL) */
#define _FS_EXFAT       0   /* exFAT cards (> 32 GB) are not supported: format FAT32 */
#define _FS_NORTC       1   /* SRH: no RTC; irrelevant read-only */
#define _NORTC_MON      1
#define _NORTC_MDAY     1
#define _NORTC_YEAR     2026
#define _FS_LOCK        0   /* SRH: no lock table (single caller, read-only) */
#define _FS_REENTRANT   0   /* single-threaded: no RTOS */
#define _FS_TIMEOUT     1000
#define _SYNC_t         void *

#endif /* _FFCONF */
