/*
 * libhakios-bluetool.dylib: answer bluetoothd's XPC requests to BlueTool with result=0 (iOS 26/27;
 * etc/inject.conf names BlueTool).
 *
 * bluetoothd's chip bring-up sends XPC "RunBuiltinScript" ("boot", "init", ...) to com.apple.BlueTool
 * before it ever opens com.apple.uart.sk.bluetooth. On a non-Apple board (platform t8030) BlueTool
 * has no /etc/bluetool/<platform>.<script>.script, fails getFirmwarePosForPlatform, loops on Wi-Fi
 * detection ("No WiFi - Iteration %d"), and replies result=10 or 13, causing bluetoothd to abort
 * chipset boot/power-on. The kernel (bt_uart.c) already loads QCA6490 firmware and NVM before Darwin
 * starts, so BlueTool's scripts have nothing to do here.
 *
 * Interposing xpc_connection_set_event_handler lets us answer "RunBuiltinScript" and "RunCommand"
 * immediately with result=0 without waiting for BlueTool's Wi-Fi retry loop.
 */
#include <Block.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

typedef void *xpc_object_t;
typedef void *xpc_connection_t;
typedef const void *xpc_type_t;
typedef void (^xpc_handler_t)(xpc_object_t object);

extern const struct _xpc_type_s _xpc_type_dictionary;
#define XPC_TYPE_DICTIONARY (&_xpc_type_dictionary)

extern xpc_type_t xpc_get_type(xpc_object_t object);
extern xpc_object_t xpc_dictionary_get_value(xpc_object_t xdict, const char *key);
extern const char *xpc_dictionary_get_string(xpc_object_t xdict, const char *key);
extern xpc_object_t xpc_dictionary_create_reply(xpc_object_t original);
extern void xpc_dictionary_set_int64(xpc_object_t xdict, const char *key, int64_t value);
extern void xpc_dictionary_set_string(xpc_object_t xdict, const char *key, const char *value);
extern void xpc_connection_send_message(xpc_connection_t connection, xpc_object_t message);
extern void xpc_connection_set_event_handler(xpc_connection_t connection, xpc_handler_t handler);
extern void xpc_release(xpc_object_t object);

static void
say(const char *format, ...)
{
	char line[256];
	va_list ap;
	int fd;

	va_start(ap, format);
	vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	fd = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (fd >= 0) {
		write(fd, line, strlen(line));
		close(fd);
	}
}

static bool
handle_bluetool_message(xpc_connection_t conn, xpc_object_t event)
{
	xpc_object_t args, script_val, cmd_val, reply;
	const char *script = NULL;
	static int logged;

	if (event == NULL || xpc_get_type(event) != XPC_TYPE_DICTIONARY) {
		return false;
	}
	args = xpc_dictionary_get_value(event, "kMsgArgs");
	if (args == NULL || xpc_get_type(args) != XPC_TYPE_DICTIONARY) {
		return false;
	}
	script_val = xpc_dictionary_get_value(args, "script");
	cmd_val = xpc_dictionary_get_value(args, "command");
	if (script_val == NULL && cmd_val == NULL) {
		return false;
	}

	reply = xpc_dictionary_create_reply(event);
	if (reply != NULL) {
		xpc_dictionary_set_int64(reply, "result", 0);
		if (script_val != NULL) {
			script = xpc_dictionary_get_string(args, "script");
			xpc_dictionary_set_int64(reply, "manufacturer", 0);
			xpc_dictionary_set_string(reply, "firmware", "");
		} else {
			xpc_dictionary_set_string(reply, "output", "");
		}
		xpc_connection_send_message(conn, reply);
		xpc_release(reply);
	}

	if (logged < 16) {
		logged++;
		say("bluetool: answered %s (%s) with result=0\n",
		    script_val != NULL ? "script" : "command",
		    script != NULL ? script : "-");
	}
	return true;
}

static void
watched_xpc_connection_set_event_handler(xpc_connection_t connection, xpc_handler_t handler)
{
	xpc_handler_t orig = handler != NULL ? Block_copy(handler) : NULL;

	xpc_connection_set_event_handler(connection, ^(xpc_object_t event) {
		if (handle_bluetool_message(connection, event)) {
			return;
		}
		if (orig != NULL) {
			orig(event);
		}
	});
}

__attribute__((used)) static struct {
	const void *ours, *theirs;
} interposed[] __attribute__((section("__DATA,__interpose"))) = {
	{ (const void *)watched_xpc_connection_set_event_handler, (const void *)xpc_connection_set_event_handler },
};

__attribute__((constructor))
static void
bluetool_init(void)
{
	const char *name = getprogname();

	if (name != NULL && strcmp(name, "BlueTool") == 0) {
		say("bluetool: XPC RunBuiltinScript/RunCommand stub active\n");
	}
}
