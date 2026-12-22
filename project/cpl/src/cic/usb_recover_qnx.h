/* Getting the CIC's USB back when it hangs (usb_recover_qnx.c): logs of the EHCI controller's state,
 * switching the port off and on, and stopping and starting io-usb. Off QNX: stubs that fail. */
#ifndef CIC_USB_RECOVER_QNX_H
#define CIC_USB_RECOVER_QNX_H

/* One log line with the EHCI controller's PCI status, command, status and port registers. Only reads. */
void cp_ehci_log(const char *when);

/* With logs on: the controller's list of bulk and control queues, twice, 20 ms apart. Only reads. */
void cp_ehci_log_queues(void);

/* Something on an EHCI port: 1, nothing: 0, not known: -1. */
int cp_ehci_connected(void);

/* Takes the power from the EHCI ports with something on them for 1 s: io-usb should report the phone removed and
 * then inserted. 0 = switched off and on, -1 = not possible. */
int cp_ehci_port_cycle(void);

/* Ends io-usb (SIGKILL, with the controllers' interrupts and bus mastering off) if it runs, and resets the
 * controllers. 0 = it is gone and they are quiet, -1 = it was left running, -2 = killed, but it is not gone yet or
 * a controller did not reset: call it again later.
 * Every connection to io-usb in this process is dead after it: disconnect them before cp_iousb_start(). */
int cp_iousb_stop(void);
/* Starts io-usb as the CIC's starter does and waits for its name. 0, or -1. */
int cp_iousb_start(void);

#endif
