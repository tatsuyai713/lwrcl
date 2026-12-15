// Compatibility for zenoh-c on older Android releases. Linked only into
// libzenohc, using --wrap so these definitions never interpose on libc.
#include <errno.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#if __ANDROID_API__ < 24
// SIOCGIFCONF lists IPv4 interfaces (including loopback). Applications on
// API 19-23 should use IPv4 endpoints. Each entry owns its backing storage.
// pnet_datalink passes both the address and mask to pnet_sys as references
// to sockaddr_storage. Provide the full size and alignment even for IPv4.
union interface_address {
    struct sockaddr addr;
    struct sockaddr_storage storage;
};

struct ipv4_interface {
    struct ifaddrs info;
    char name[IFNAMSIZ];
    union interface_address address;
    union interface_address mask;
    union interface_address broadcast;
};

void __wrap_freeifaddrs(struct ifaddrs *p) {
    while (p) {
        struct ifaddrs *next = p->ifa_next;
        free(p);
        p = next;
    }
}

int __wrap_getifaddrs(struct ifaddrs **out) {
    if (!out) { errno = EINVAL; return -1; }
    *out = NULL;
    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return -1;
    struct ifconf list = {0};
    int size = 16 * sizeof(struct ifreq);
    for (;;) {
        list.ifc_buf = malloc(size);
        if (!list.ifc_buf) goto fail;
        list.ifc_len = size;
        if (ioctl(fd, SIOCGIFCONF, &list) < 0) goto fail;
        if (list.ifc_len <= size - (int)sizeof(struct ifreq)) break;
        if (size >= 1024*1024) { errno = EOVERFLOW; goto fail; }
        free(list.ifc_buf);
        size *= 2;
    }
    for (int i = 0; i < list.ifc_len / (int)sizeof(struct ifreq); i++) {
        struct ifreq req = list.ifc_req[i];
        if (req.ifr_addr.sa_family != AF_INET || ioctl(fd, SIOCGIFFLAGS, &req) != 0) continue;
        struct ipv4_interface *entry = calloc(1, sizeof(*entry));
        if (!entry) goto fail;
        memcpy(entry->name, req.ifr_name, IFNAMSIZ - 1);
        entry->info.ifa_name = entry->name;
        entry->info.ifa_flags = (unsigned short)req.ifr_flags;
        entry->address.addr = list.ifc_req[i].ifr_addr;
        entry->info.ifa_addr = &entry->address.addr;
        if (!ioctl(fd, SIOCGIFNETMASK, &req)) {
            entry->mask.addr = req.ifr_netmask;
            entry->info.ifa_netmask = &entry->mask.addr;
        }
        if ((entry->info.ifa_flags & IFF_BROADCAST) && !ioctl(fd, SIOCGIFBRDADDR, &req)) {
            entry->broadcast.addr = req.ifr_broadaddr;
            entry->info.ifa_broadaddr = &entry->broadcast.addr;
        }
        entry->info.ifa_next = *out;
        *out = &entry->info;
    }
    free(list.ifc_buf);
    close(fd);
    return 0;
fail: {
    int error = errno;
    __wrap_freeifaddrs(*out);
    *out = NULL;
    free(list.ifc_buf);
    close(fd);
    errno = error;
    return -1;
}
}
#endif

#if __ANDROID_API__ < 21
#include <sys/epoll.h>
#include <signal.h>
#include <link.h>
#include <dlfcn.h>
int __wrap_epoll_create1(int flags) {
    if (flags & ~O_CLOEXEC) { errno = EINVAL; return -1; }
    int fd = epoll_create(1);
    if (fd >= 0 && flags && fcntl(fd, F_SETFD, FD_CLOEXEC) < 0) {
        int error = errno;
        close(fd);
        errno = error;
        return -1;
    }
    return fd;
}
sighandler_t __wrap_signal(int sig, sighandler_t handler) {
    struct sigaction action = {0}, old;
    action.sa_handler = handler;
    action.sa_flags = SA_RESTART;
    sigemptyset(&action.sa_mask);
    return sigaction(sig, &action, &old) ? SIG_ERR : old.sa_handler;
}
// Rust stack unwinding may query loaded modules. Pre-Lollipop loaders
// need not provide this API. In that case no module metadata is available.
typedef int (*visitor)(struct dl_phdr_info*, size_t, void*);
int __wrap_dl_iterate_phdr(visitor callback, void *data) {
    typedef int (*iterate_fn)(visitor, void*);
    iterate_fn iterate = (iterate_fn)dlsym(RTLD_DEFAULT, "dl_iterate_phdr");
    return iterate ? iterate(callback, data) : 0;
}
#endif
