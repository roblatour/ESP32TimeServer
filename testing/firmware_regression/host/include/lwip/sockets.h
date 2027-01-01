#pragma once
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include "sys/time.h"
typedef uint32_t socklen_t;
typedef uint8_t sa_family_t;
typedef uint16_t in_port_t;
typedef uint32_t in_addr_t;
#define AF_UNSPEC 0
#define AF_INET 2
#define AF_INET6 10
#define PF_INET AF_INET
#define PF_INET6 AF_INET6
#define SOCK_STREAM 1
#define SOCK_DGRAM 2
#define SOCK_RAW 3
#define IPPROTO_IP 0
#define IPPROTO_TCP 6
#define IPPROTO_UDP 17
#define IPPROTO_IPV6 41
#define SOL_SOCKET 0xfff
#define SO_REUSEADDR 0x0004
#define SO_BROADCAST 0x0020
#define SO_RCVTIMEO 0x1006
#define SO_SNDTIMEO 0x1005
#define SO_RCVBUF 0x1002
#define IP_TOS 1
#define IP_TTL 2
#define IP_MULTICAST_TTL 5
#define IP_MULTICAST_IF 6
#define IP_MULTICAST_LOOP 7
#define IP_ADD_MEMBERSHIP 3
#define IP_DROP_MEMBERSHIP 4
#define IPV6_V6ONLY 27
#define IPV6_JOIN_GROUP 12
#define IPV6_LEAVE_GROUP 13
#define IPV6_MULTICAST_IF 17
#define IPV6_MULTICAST_HOPS 18
#define IPV6_MULTICAST_LOOP 19
#define MSG_DONTWAIT 0x08
#define MSG_PEEK 0x01
#define F_GETFL 3
#define F_SETFL 4
#define O_NONBLOCK 1
#define INADDR_ANY ((uint32_t)0x00000000UL)
#define INADDR_LOOPBACK ((uint32_t)0x7f000001UL)
#define INADDR_NONE ((uint32_t)0xffffffffUL)
#define INET_ADDRSTRLEN 16
#define INET6_ADDRSTRLEN 46
#ifndef EWOULDBLOCK
#define EWOULDBLOCK 140
#endif
#ifndef EAGAIN
#define EAGAIN 11
#endif
struct in_addr
{
    in_addr_t s_addr;
};
struct in6_addr
{
    union
    {
        uint32_t u32_addr[4];
        uint8_t u8_addr[16];
    } un;
};
#define s6_addr un.u8_addr
#define s6_addr32 un.u32_addr
struct sockaddr
{
    uint8_t sa_len;
    sa_family_t sa_family;
    char sa_data[14];
};
struct sockaddr_in
{
    uint8_t sin_len;
    sa_family_t sin_family;
    in_port_t sin_port;
    struct in_addr sin_addr;
    char sin_zero[8];
};
struct sockaddr_in6
{
    uint8_t sin6_len;
    sa_family_t sin6_family;
    in_port_t sin6_port;
    uint32_t sin6_flowinfo;
    struct in6_addr sin6_addr;
    uint32_t sin6_scope_id;
};
struct sockaddr_storage
{
    uint8_t s2_len;
    sa_family_t ss_family;
    char s2_data1[2];
    uint32_t s2_data2[3];
    uint32_t s2_data3[3];
};
struct ip_mreq
{
    struct in_addr imr_multiaddr;
    struct in_addr imr_interface;
};
struct ipv6_mreq
{
    struct in6_addr ipv6mr_multiaddr;
    unsigned int ipv6mr_interface;
};
struct fd_set_host
{
    uint32_t bits[2];
};
typedef struct fd_set_host fd_set;
#define FD_SETSIZE 64
#define FD_ZERO(set) ((set)->bits[0] = (set)->bits[1] = 0)
#define FD_SET(fd, set) ((set)->bits[(fd) / 32] |= (1u << ((fd) % 32)))
#define FD_CLR(fd, set) ((set)->bits[(fd) / 32] &= ~(1u << ((fd) % 32)))
#define FD_ISSET(fd, set) (((set)->bits[(fd) / 32] & (1u << ((fd) % 32))) != 0)
int socket(int domain, int type, int protocol);
int bind(int s, const struct sockaddr *name, socklen_t namelen);
int connect(int s, const struct sockaddr *name, socklen_t namelen);
int listen(int s, int backlog);
int accept(int s, struct sockaddr *addr, socklen_t *addrlen);
int shutdown(int s, int how);
int closesocket(int s);
int setsockopt(int s, int level, int optname, const void *opval, socklen_t optlen);
int getsockopt(int s, int level, int optname, void *opval, socklen_t *optlen);
int getsockname(int s, struct sockaddr *name, socklen_t *namelen);
int getpeername(int s, struct sockaddr *name, socklen_t *namelen);
ptrdiff_t recvfrom(int s, void *mem, size_t len, int flags, struct sockaddr *from, socklen_t *fromlen);
ptrdiff_t recv(int s, void *mem, size_t len, int flags);
ptrdiff_t sendto(int s, const void *dataptr, size_t size, int flags, const struct sockaddr *to, socklen_t tolen);
ptrdiff_t send(int s, const void *dataptr, size_t size, int flags);
int select(int maxfdp1, fd_set *readset, fd_set *writeset, fd_set *exceptset, struct timeval *timeout);
int fcntl(int s, int cmd, ...);
int close(int s);
uint16_t htons(uint16_t n);
uint16_t ntohs(uint16_t n);
uint32_t htonl(uint32_t n);
uint32_t ntohl(uint32_t n);
const char *inet_ntop(int af, const void *src, char *dst, socklen_t size);
int inet_pton(int af, const char *src, void *dst);
#define IN6_IS_ADDR_V4MAPPED(a) \
    ((((const uint32_t *)(a))[0] == 0) && (((const uint32_t *)(a))[1] == 0) && (((const uint32_t *)(a))[2] == htonl(0x0000ffffUL)))
#define IN6_IS_ADDR_LINKLOCAL(a) ((((const uint8_t *)(a))[0] == 0xfe) && ((((const uint8_t *)(a))[1] & 0xc0) == 0x80))
extern const struct in6_addr in6addr_any;

