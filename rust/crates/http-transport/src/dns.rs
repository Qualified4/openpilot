//! Name resolution failures carry their own type through ureq's `Error::Io`.
//!
//! The standard library reports a failed `getaddrinfo` as an uncategorized
//! `io::Error`, which callers cannot tell from a local install fault. Every
//! `io::Error` the default resolver returns comes from the lookup itself, so
//! wrapping it here marks exactly the resolution step.
use std::{fmt, io};
use ureq::unversioned::{
    resolver::{DefaultResolver, ResolvedSocketAddrs, Resolver},
    transport::NextTimeout,
};

/// The host name could not be resolved (no DNS, no route to the resolver, unknown name).
#[derive(Debug)]
pub struct NameResolution(io::Error);

impl NameResolution {
    #[must_use]
    pub fn get_ref(&self) -> &io::Error {
        &self.0
    }
}
impl fmt::Display for NameResolution {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.0.fmt(formatter)
    }
}
impl std::error::Error for NameResolution {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        Some(&self.0)
    }
}

/// Is this I/O error a failed host name lookup?
#[must_use]
pub fn is_name_resolution(error: &io::Error) -> bool {
    error
        .get_ref()
        .is_some_and(|inner| inner.is::<NameResolution>())
}

#[derive(Debug, Default)]
pub(crate) struct TypedResolver(DefaultResolver);
impl Resolver for TypedResolver {
    fn resolve(
        &self,
        uri: &ureq::http::Uri,
        config: &ureq::config::Config,
        timeout: NextTimeout,
    ) -> Result<ResolvedSocketAddrs, ureq::Error> {
        self.0
            .resolve(uri, config, timeout)
            .map_err(|error| match error {
                ureq::Error::Io(error) => ureq::Error::Io(typed(error)),
                error => error,
            })
    }
}

fn typed(error: io::Error) -> io::Error {
    io::Error::new(error.kind(), NameResolution(error))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_failed_lookup_is_typed_and_keeps_its_message_and_kind() {
        // What std returns for EAI_AGAIN on the device (2026-11-30 delivery status).
        let lookup = io::Error::other(
            "failed to lookup address information: Temporary failure in name resolution",
        );
        let kind = lookup.kind();
        let error = typed(lookup);
        assert!(is_name_resolution(&error));
        assert_eq!(error.kind(), kind);
        assert_eq!(
            ureq::Error::Io(error).to_string(),
            "io: failed to lookup address information: Temporary failure in name resolution"
        );
        assert!(!is_name_resolution(&io::Error::other("disk")));
    }

    #[test]
    fn an_unresolvable_host_through_the_agent_is_a_name_resolution_error() {
        let agent = crate::socket_timeout_agent_typed_dns(
            ureq::Agent::config_builder().build(),
            std::time::Duration::from_secs(5),
        );
        // glibc refuses a 64-byte label before asking any server (EAI_NONAME),
        // so this lookup fails the same way with or without a network.
        let error = agent
            .get(format!("http://{}.invalid/", "a".repeat(64)))
            .call()
            .expect_err("reserved name resolved");
        match error {
            ureq::Error::Io(error) => assert!(is_name_resolution(&error), "{error:?}"),
            error => panic!("unexpected lookup error: {error:?}"),
        }
    }
}
