/*! \file oai_sctp_internal.h
 * \brief Backend entry points behind oai_sctp.h. Not a public interface --
 *        include oai_sctp.h instead. Only oai_sctp.c and the backends use this.
 *
 * DELIBERATELY FREE OF BOTH <netinet/sctp.h> AND <usrsctp.h>. Those two headers
 * declare the same struct and constant names and cannot be included in one
 * translation unit. Worse, usrsctp ships its own netinet/sctp.h and exports its
 * directory as a PUBLIC include, so anything linking the usrsctp target gets
 * FreeBSD's netinet/sctp.h in place of the system one -- which is how a file
 * that never mentions usrsctp ends up failing on a missing MSG_NOTIFICATION.
 *
 * So this header describes the backend boundary in plain integers and one POD
 * struct of our own. The kernel side converts to struct sctp_sndrcvinfo; the
 * usrsctp side converts from struct sctp_rcvinfo. Neither header crosses the
 * boundary, and no struct layout is assumed to be shared between them.
 */

#ifndef OAI_SCTP_INTERNAL_H_
#define OAI_SCTP_INTERNAL_H_

#include <stdbool.h>
#include <stdint.h>
#include <sys/socket.h>
#include <sys/types.h>

/* The receive metadata OAI actually consumes, in a layout we own.
 *
 * The two message flags are booleans rather than a flags word ON PURPOSE. The
 * two stacks number them differently -- MSG_NOTIFICATION is 0x8000 on Linux and
 * 0x2000 in usrsctp, MSG_EOR is 0x80 on Linux and 0x8 -- so passing a raw flags
 * word across this boundary silently means the wrong thing. sctp_eNB_task.c
 * tests both: it would have missed every SCTP_ASSOC_CHANGE and rejected every
 * message as truncated. The backend reports what happened; oai_sctp.c re-encodes
 * it using the system constants. */
typedef struct {
  uint16_t stream;
  uint16_t ssn;
  uint16_t flags;
  uint32_t ppid;
  uint32_t context;
  uint32_t timetolive;
  uint32_t tsn;
  uint32_t cumtsn;
  uint32_t assoc_id;
  bool notification; /* this is an SCTP notification, not user data */
  bool eor;          /* end of record: the message is complete */
} oai_sctp_rcvinfo_t;

#ifdef ENABLE_USRSCTP
/* Brings up the userspace stack. Must be called from a thread with DEFAULT
 * scheduling and an unrestricted affinity mask: usrsctp's raw-socket mode
 * creates receive threads, and pthreads inherit the creating thread's policy,
 * priority and CPU mask. Starting it from a real-time thread would pin those
 * receive threads onto that thread's core at its priority. Returns 0 on
 * success. Idempotent. */
int oai_sctp_usr_init(void);

int oai_sctp_usr_socket(int domain, int type, int protocol);
int oai_sctp_usr_bind(int sd, const struct sockaddr *addr, socklen_t addrlen);
int oai_sctp_usr_bindx(int sd, struct sockaddr *addrs, int addrcnt, int flags);
int oai_sctp_usr_connectx(int sd, struct sockaddr *addrs, int addrcnt, uint32_t *assoc_id);
int oai_sctp_usr_listen(int sd, int backlog);
int oai_sctp_usr_accept(int sd, struct sockaddr *addr, socklen_t *addrlen);
int oai_sctp_usr_peeloff(int sd, uint32_t assoc_id);
int oai_sctp_usr_close(int sd);
int oai_sctp_usr_setsockopt(int sd, int level, int optname, const void *optval, socklen_t optlen);
int oai_sctp_usr_getsockopt(int sd, int level, int optname, void *optval, socklen_t *optlen);
ssize_t oai_sctp_usr_recvmsg(int sd, void *buf, size_t len, struct sockaddr *from,
                             socklen_t *fromlen, oai_sctp_rcvinfo_t *rcv, int *msg_flags);
ssize_t oai_sctp_usr_sendmsg(int sd, const void *buf, size_t len, const struct sockaddr *to,
                             socklen_t tolen, uint32_t ppid, uint32_t flags,
                             uint16_t stream_no, uint32_t timetolive, uint32_t context);
int oai_sctp_usr_getpaddrs(int sd, uint32_t id, struct sockaddr **addrs);
void oai_sctp_usr_freepaddrs(struct sockaddr *addrs);
int oai_sctp_usr_getladdrs(int sd, uint32_t id, struct sockaddr **addrs);
void oai_sctp_usr_freeladdrs(struct sockaddr *addrs);
#endif /* ENABLE_USRSCTP */

#endif /* OAI_SCTP_INTERNAL_H_ */
