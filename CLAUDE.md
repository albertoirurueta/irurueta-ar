# irurueta-ar

## Javadoc must pass the site build

CI runs two Maven commands, and the second one is stricter about Javadoc than the first:

```bash
mvn clean jacoco:prepare-agent install jacoco:report javadoc:jar source:jar -P '!extras'
mvn site -Djacoco.skip -DskipTests -P '!extras'
```

`javadoc:jar` only checks public and protected members. `mvn site` generates the Javadoc report with
`<show>private</show>` (see `<reporting>` in `pom.xml`), so it also checks private and package-private
members, and any Javadoc *error* there fails the build. Passing tests, `mvn install` or `javadoc:jar`
does not prove the Javadoc is valid.

Before committing any change that touches Javadoc or a method signature in `src/main/java`, run:

```bash
mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'
```

and make sure it ends in `BUILD SUCCESS`. Javadoc warnings (missing comments, default constructors) do not
fail the build; errors do.

### Same-named exceptions

Several irurueta libraries declare exceptions with the same simple name, for example
`com.irurueta.geometry.estimators.NotReadyException` and `com.irurueta.numerical.NotReadyException`
(likewise `LockedException`). In a `@throws` tag the simple name resolves to the *imported* class. When a
method's `throws` clause uses a fully qualified name because the simple name is already imported from
another package, the `@throws` tag must use the same fully qualified name:

```java
/**
 * @throws com.irurueta.numerical.NotReadyException if the fitter is not ready.
 */
private boolean fit(...) throws com.irurueta.numerical.NotReadyException { ... }
```

Otherwise Javadoc fails with `error: exception not thrown: ...`. More generally, every `@throws` tag must
name an exception the method actually declares, on private methods too.
