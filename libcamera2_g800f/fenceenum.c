/* Enumerate sync_fence fds of a process, resolve fence names via
 * SYNC_IOC_FENCE_INFO (kernel 3.4 sw_sync). Usage: fenceenum <pid> */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dirent.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/stat.h>

struct sync_fence_info_data {
    unsigned int len;
    char name[32];
    int status;
    unsigned char pt_info[0];
};

/* _IOWR('>', 2, 40) */
#define SYNC_IOC_FENCE_INFO 0xc0283e02

struct nameent { char name[40]; int active, signaled, error; };

int main(int argc, char **argv)
{
    char path[128], linkbuf[256];
    DIR *d;
    struct dirent *de;
    struct nameent tbl[256];
    int ntbl = 0, nfd = 0, nfence = 0, nfinfo = 0;

    if (argc < 2) { fprintf(stderr, "usage: %s <pid>\n", argv[0]); return 1; }
    snprintf(path, sizeof(path), "/proc/%s/fd", argv[1]);
    d = opendir(path);
    if (!d) { perror("opendir"); return 1; }

    memset(tbl, 0, sizeof(tbl));
    while ((de = readdir(d)) != NULL) {
        if (de->d_name[0] == '.') continue;
        snprintf(path, sizeof(path), "/proc/%s/fd/%s", argv[1], de->d_name);
        int l = readlink(path, linkbuf, sizeof(linkbuf) - 1);
        if (l < 0) continue;
        linkbuf[l] = 0;
        nfd++;
        if (!strstr(linkbuf, "sync_fence")) continue;
        nfence++;
        int fd = open(path, O_RDONLY);
        if (fd < 0) continue;
        char buf[2048];
        memset(buf, 0, sizeof(buf));
        struct sync_fence_info_data *fi = (void *)buf;
        fi->len = sizeof(buf);
        if (ioctl(fd, SYNC_IOC_FENCE_INFO, fi) == 0) {
            nfinfo++;
            int i;
            for (i = 0; i < ntbl; i++)
                if (!strcmp(tbl[i].name, fi->name)) break;
            if (i == ntbl && ntbl < 256) { strncpy(tbl[i].name, fi->name, 39); ntbl++; }
            if (i < ntbl) {
                if (fi->status == 1) tbl[i].signaled++;
                else if (fi->status == 0) tbl[i].active++;
                else tbl[i].error++;
            }
        }
        close(fd);
    }
    closedir(d);
    printf("pid=%s total_fds=%d sync_fence_fds=%d info_ok=%d\n", argv[1], nfd, nfence, nfinfo);
    for (int i = 0; i < ntbl; i++)
        printf("%6d %s  (active=%d signaled=%d err=%d)\n",
               tbl[i].active + tbl[i].signaled + tbl[i].error,
               tbl[i].name, tbl[i].active, tbl[i].signaled, tbl[i].error);
    return 0;
}
